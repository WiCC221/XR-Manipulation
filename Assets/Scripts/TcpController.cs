using System;
using System.Collections.Concurrent;
using System.IO;
using System.Net.Sockets;
using System.Text;
using System.Threading;
using System.Threading.Tasks;
using UnityEngine;

public class TcpController : MonoBehaviour
{
    private enum EulerComponent
    {
        X,
        Y,
        Z
    }

    [Header("Server")]
    [SerializeField] private string serverIp = "192.168.31.39";
    [SerializeField] private int serverPort = 8888;
    [SerializeField] private bool connectOnStart = true;

    [Header("Command")]
    [SerializeField] private float sendRateHz = 20f;
    [SerializeField] private bool includeAiMode = true;
    [SerializeField, Range(0, 1)] private int aiMode = 0;

    [Header("Robot Joints")]
    [SerializeField] public Transform[] robotJoints = new Transform[6];
    [SerializeField] private Transform[] jointDriveNodes = new Transform[6];
    [SerializeField] private float[] poseOffset = new float[6] { 0f, 90f, 90f, -90f, -180f, 0f };
    [SerializeField] private Vector3[] jointEulerBase = new Vector3[6]
    {
        new Vector3(-180f, 0f, 0f),
        new Vector3(-90f, 0f, 90f),
        new Vector3(0f, -90f, 0f),
        new Vector3(0f, 90f, 0f),
        new Vector3(180f, 0f, 90f),
        Vector3.zero
    };
    // 固定分量顺序: Y X Y Y X X
    private static readonly EulerComponent[] ControlledComponents =
    {
        EulerComponent.Y,
        EulerComponent.X,
        EulerComponent.Y,
        EulerComponent.Y,
        EulerComponent.X,
        EulerComponent.X
    };

    [Header("Keypad Rotation Test")]
    [SerializeField] private bool enableKeypadRotationTest = false;
    [SerializeField] private float keypadRotateSpeed = 90f;
    // shoulder_pan(Y), shoulder_lift(X), elbow_flex(Y), wrist_flex(Y), wrist_roll(X)
    [SerializeField] private Vector3[] keypadRotateAxes = new Vector3[5]
    {
        Vector3.up,
        Vector3.right,
        Vector3.up,
        Vector3.up,
        Vector3.right,
    };

    private TcpClient client;
    private NetworkStream stream;
    private StreamReader streamReader;
    private CancellationTokenSource cts;
    private readonly ConcurrentQueue<float[]> receivedQueue = new ConcurrentQueue<float[]>();
    private bool isConnecting;
    private bool isSending;
    private int[] lastCommand = new int[6];
    private float nextSendTime;
    private float[] latestPose;
    private bool poseUpdated;
    private bool keypadBaseInitialized;
    private readonly Vector3[] keypadBaseEuler = new Vector3[5];
    private readonly float[] keypadAngleAccum = new float[5];

    public event Action<float[]> ArrayReceived;

    public bool IsConnected => client != null && client.Connected;

    private async void Start()
    {
        if (connectOnStart)
        {
            await ConnectAsync();
        }
    }

    private void Update()
    {
        HandleKeypadRotationTest();
        TrySendCommandByKeyboard();

        while (receivedQueue.TryDequeue(out float[] receivedArray))
        {
            Debug.Log($"收到服务端JSON数组: [{string.Join(", ", receivedArray)}]");
            latestPose = receivedArray;
            poseUpdated = true;
            ArrayReceived?.Invoke(receivedArray);
        }
        if (poseUpdated)
        {
            ApplyPoseToRobot(latestPose);
            poseUpdated = false;
        }
    }

    private void HandleKeypadRotationTest()
    {
        if (!enableKeypadRotationTest)
        {
            return;
        }

        EnsureKeypadRotationBase();

        // Key mapping: 1/2->joint0 -, +; 3/4->joint1 -, +; 5/6->joint2 -, +; 7/8->joint3 -, +; 9/0->joint4 -, +
        ApplyJointRotationDelta(0, KeyCode.Keypad1, KeyCode.Keypad2);
        ApplyJointRotationDelta(1, KeyCode.Keypad3, KeyCode.Keypad4);
        ApplyJointRotationDelta(2, KeyCode.Keypad5, KeyCode.Keypad6);
        ApplyJointRotationDelta(3, KeyCode.Keypad7, KeyCode.Keypad8);
        ApplyJointRotationDelta(4, KeyCode.Keypad9, KeyCode.Keypad0);
    }

    private void EnsureKeypadRotationBase()
    {
        if (keypadBaseInitialized)
        {
            return;
        }

        for (int i = 0; i < 5; i++)
        {
            keypadAngleAccum[i] = 0f;
            Transform drive = GetDriveNode(i);
            if (drive != null)
            {
                keypadBaseEuler[i] = drive.localEulerAngles;
            }
            else
            {
                keypadBaseEuler[i] = Vector3.zero;
            }
        }

        keypadBaseInitialized = true;
    }

    private void ApplyJointRotationDelta(int jointIndex, KeyCode negativeKey, KeyCode positiveKey)
    {
        Transform joint = GetDriveNode(jointIndex);
        if (joint == null)
        {
            return;
        }

        float input = 0f;
        if (Input.GetKey(negativeKey))
        {
            input -= 1f;
        }
        if (Input.GetKey(positiveKey))
        {
            input += 1f;
        }

        if (Mathf.Approximately(input, 0f))
        {
            return;
        }

        Vector3 axis = jointIndex < keypadRotateAxes.Length
            ? keypadRotateAxes[jointIndex]
            : Vector3.up;

        if (axis == Vector3.zero)
        {
            return;
        }

        float deltaAngle = input * keypadRotateSpeed * Time.deltaTime;
        keypadAngleAccum[jointIndex] += deltaAngle;

        Vector3 euler = keypadBaseEuler[jointIndex];
        if (axis == Vector3.right)
        {
            euler.x += keypadAngleAccum[jointIndex];
        }
        else if (axis == Vector3.up)
        {
            euler.y += keypadAngleAccum[jointIndex];
        }
        else
        {
            euler.z += keypadAngleAccum[jointIndex];
        }

        joint.localEulerAngles = euler;
    }

    private Transform GetDriveNode(int jointIndex)
    {
        if (jointIndex < 0)
        {
            return null;
        }

        if (jointIndex < jointDriveNodes.Length && jointDriveNodes[jointIndex] != null)
        {
            return jointDriveNodes[jointIndex];
        }

        if (jointIndex < robotJoints.Length)
        {
            return robotJoints[jointIndex];
        }

        return null;
    }

    // private void LateUpdate()
    // {
    //     if (!hasLatestPose || latestPose == null)
    //     {
    //         return;
    //     }

    //     ApplyPoseToRobot(latestPose);
    // }

    private void TrySendCommandByKeyboard()
    {
        if (!IsConnected || stream == null || isSending)
        {
            return;
        }

        int[] command = BuildCommandPacket();
        bool changed = HasCommandChanged(command, lastCommand);
        bool timeReached = Time.time >= nextSendTime;

        if (!changed && !timeReached)
        {
            return;
        }

        if (sendRateHz <= 0f)
        {
            sendRateHz = 20f;
        }

        if (lastCommand.Length != command.Length)
        {
            lastCommand = new int[command.Length];
        }

        Array.Copy(command, lastCommand, command.Length);
        nextSendTime = Time.time + (1f / sendRateHz);
        _ = SendCommandInternalAsync(command);
    }

    private async Task SendCommandInternalAsync(int[] command)
    {
        isSending = true;
        try
        {
            await SendArrayAsync(command);
        }
        finally
        {
            isSending = false;
        }
    }

    private int[] BuildCommandPacket()
    {
        var baseCommand = BuildKeyboardCommand();
        if (!includeAiMode)
        {
            return baseCommand;
        }

        var packet = new int[6];
        for (int i = 0; i < 5; i++)
        {
            packet[i] = baseCommand[i];
        }

        packet[5] = Mathf.Clamp(aiMode, 0, 1);
        return packet;
    }

    private static int[] BuildKeyboardCommand()
    {
        var command = new int[5];
        command[0] = GetAxisFromKeys(KeyCode.W, KeyCode.S);
        command[1] = GetAxisFromKeys(KeyCode.D, KeyCode.A);
        command[2] = GetAxisFromKeys(KeyCode.UpArrow, KeyCode.DownArrow);
        command[3] = GetAxisFromKeys(KeyCode.RightArrow, KeyCode.LeftArrow);
        command[4] = 0;
        return command;
    }

    private static int GetAxisFromKeys(KeyCode positiveKey, KeyCode negativeKey)
    {
        bool positivePressed = Input.GetKey(positiveKey);
        bool negativePressed = Input.GetKey(negativeKey);

        if (positivePressed == negativePressed)
        {
            return 0;
        }

        return positivePressed ? 1 : -1;
    }

    private static bool HasCommandChanged(int[] current, int[] previous)
    {
        if (current.Length != previous.Length)
        {
            return true;
        }

        for (int i = 0; i < current.Length; i++)
        {
            if (current[i] != previous[i])
            {
                return true;
            }
        }

        return false;
    }

    private void ApplyPoseToRobot(float[] poseArray)
    {
        if (poseArray == null || poseArray.Length < 6)
        {
            return;
        }

        for (int i = 0; i < 6; i++)
        {
            Transform joint = GetDriveNode(i);
            if (joint == null)
            {
                continue;
            }

            float offset = i < poseOffset.Length ? poseOffset[i] : 0f;
            float processedAngle = poseArray[i] - offset;

            Vector3 eulerBase = i < jointEulerBase.Length ? jointEulerBase[i] : joint.localEulerAngles;
            EulerComponent component = i < ControlledComponents.Length ? ControlledComponents[i] : EulerComponent.Y;

            if (component == EulerComponent.X)
            {
                eulerBase.x = processedAngle;
            }
            else if (component == EulerComponent.Y)
            {
                eulerBase.y = processedAngle;
            }
            else
            {
                eulerBase.z = processedAngle;
            }

            joint.localEulerAngles = eulerBase;
        }
    }

    public async Task ConnectAsync()
    {
        if (IsConnected || isConnecting)
        {
            return;
        }

        isConnecting = true;
        try
        {
            var newClient = new TcpClient();
            await newClient.ConnectAsync(serverIp, serverPort);

            var newStream = newClient.GetStream();
            var newCts = new CancellationTokenSource();
            var receiveToken = newCts.Token;

            client = newClient;
            stream = newStream;
            streamReader = new StreamReader(newStream, Encoding.UTF8);
            cts = newCts;

            _ = Task.Run(() => ReceiveLoopAsync(receiveToken));
            Debug.Log($"TCP 已连接: {serverIp}:{serverPort}");
        }
        catch (Exception ex)
        {
            Debug.LogError($"TCP 连接失败: {ex.Message}");
            Disconnect();
        }
        finally
        {
            isConnecting = false;
        }
    }

    public async Task SendArrayAsync(int[] data)
    {
        if (!IsConnected || stream == null)
        {
            return;
        }

        if (data == null)
        {
            Debug.LogWarning("发送数组为空");
            return;
        }

        try
        {
            string json = BuildJsonArray(data) + "\n";
            byte[] textBytes = Encoding.UTF8.GetBytes(json);
            await stream.WriteAsync(textBytes, 0, textBytes.Length);
            await stream.FlushAsync();
            Debug.Log($"已发送JSON数组: {json.Trim()}");
        }
        catch (Exception ex)
        {
            HandleConnectionError("发送数组失败", ex);
        }
    }

    public void Disconnect()
    {
        try
        {
            cts?.Cancel();
            streamReader?.Close();
            stream?.Close();
            client?.Close();
        }
        finally
        {
            cts = null;
            streamReader = null;
            stream = null;
            client = null;
            isConnecting = false;
            isSending = false;
        }
    }

    private void OnDestroy()
    {
        Disconnect();
    }

    private async Task ReceiveLoopAsync(CancellationToken token)
    {
        try
        {
            while (!token.IsCancellationRequested && IsConnected)
            {
                string line = await ReadUtf8LineAsync(token);
                if (string.IsNullOrWhiteSpace(line))
                {
                    continue;
                }

                if (!TryParseJsonArray(line, out float[] receivedPose))
                {
                    Debug.LogWarning($"无法解析服务端JSON数据: {line}");
                    continue;
                }

                receivedQueue.Enqueue(receivedPose);
            }
        }
        catch (OperationCanceledException)
        {
            // 正常取消，不需要额外处理
        }
        catch (Exception ex)
        {
            if (!token.IsCancellationRequested)
            {
                HandleConnectionError("接收数组失败", ex);
            }
        }
    }

    private void HandleConnectionError(string prefix, Exception ex)
    {
        string detail = ex is SocketException socketEx
            ? $"{socketEx.Message} (SocketError={socketEx.SocketErrorCode})"
            : ex.Message;

        Debug.LogError($"{prefix}: {detail}");
        Disconnect();
    }

    private async Task<string> ReadUtf8LineAsync(CancellationToken token)
    {
        // ReadLineAsync doesn't accept CancellationToken in Unity's .NET version;
        // cancellation is handled by closing the stream via Disconnect().
        _ = token;
        return await streamReader.ReadLineAsync();
    }

    private static string BuildJsonArray(int[] values)
    {
        if (values == null)
        {
            return "[]";
        }

        return "[" + string.Join(",", values) + "]";
    }

    private static bool TryParseJsonArray(string text, out float[] values)
    {
        values = Array.Empty<float>();
        if (string.IsNullOrWhiteSpace(text))
        {
            return false;
        }

        string trimmed = text.Trim();

        // Support both [1,2,3] and {"data":[1,2,3]}.
        int left = trimmed.IndexOf('[');
        int right = trimmed.LastIndexOf(']');
        if (left < 0 || right <= left)
        {
            return false;
        }

        string content = trimmed.Substring(left + 1, right - left - 1).Trim();
        if (content.Length == 0)
        {
            values = Array.Empty<float>();
            return true;
        }

        string[] parts = content.Split(',');
        values = new float[parts.Length];

        for (int i = 0; i < parts.Length; i++)
        {
            string part = parts[i].Trim();
            if (!float.TryParse(part, System.Globalization.NumberStyles.Float, System.Globalization.CultureInfo.InvariantCulture, out values[i]))
            {
                return false;
            }
        }

        return true;
    }
}
