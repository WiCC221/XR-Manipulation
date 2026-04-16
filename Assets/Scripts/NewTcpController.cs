using System;
using System.Collections.Concurrent;
using System.Collections.Generic;
using System.IO;
using System.Net.Sockets;
using System.Text;
using System.Threading;
using System.Threading.Tasks;
using UnityEngine;

/// <summary>
/// TCP client for SO-101 robot arm server.
/// Protocol: JSON + newline, UTF-8.
/// Send: {"joint": "shoulder_pan", "dir": 1}
/// Recv: {"shoulder_pan": 0.4, "shoulder_lift": -97.7, ...}
///
/// Keyboard Control (enable "Keyboard Control" in Inspector):
///   Q / A  —  shoulder_pan   (left / right)
///   W / S  —  shoulder_lift  (up / down)
///   E / D  —  elbow_flex     (flex / extend)
///   R / F  —  wrist_flex     (up / down)
///   T / G  —  wrist_roll     (roll +/-)
///   Y / H  —  gripper        (open / close)
/// Hold key to send continuously at sendRateHz. Release to stop.
/// </summary>
public class NewTcpController : MonoBehaviour
{
    private enum EulerComponent { X, Y, Z }

    // Joint name constants matching server protocol
    public const string SHOULDER_PAN  = "shoulder_pan";
    public const string SHOULDER_LIFT = "shoulder_lift";
    public const string ELBOW_FLEX    = "elbow_flex";
    public const string WRIST_FLEX    = "wrist_flex";
    public const string WRIST_ROLL    = "wrist_roll";
    public const string GRIPPER       = "gripper";

    [Header("Server")]
    [SerializeField] private string serverIp   = "127.0.0.1";
    [SerializeField] private int    serverPort  = 9000;
    [SerializeField] private bool   connectOnStart = true;

    [Header("Command Rate")]
    [SerializeField] private float sendRateHz = 30f;

    [Header("Robot Joints (shoulder_pan ~ gripper, 6 total)")]
    [SerializeField] public  Transform[] robotJoints    = new Transform[6];
    [SerializeField] private Transform[] jointDriveNodes = new Transform[6];

    // Same offsets / euler bases as TcpController for display mirroring
    [SerializeField] private float[]   poseOffset   = { 0f, 90f, -90f, -90f, -180f, 0f };
    // Joint 2 (elbow_flex): mirrored 180° and direction-inverted vs real robot.
    // Joint 3 (wrist_flex): direction-inverted vs real robot.
    private static readonly bool[] InvertJoint = { false, false, true, true, false, false };
    private static readonly EulerComponent[] ControlledComponents = {
        EulerComponent.Y, EulerComponent.X, EulerComponent.Y,
        EulerComponent.Y, EulerComponent.X, EulerComponent.X  // gripper uses X
    };

    // Joint name → index mapping (matches server key order)
    private static readonly string[] JointNames = {
        SHOULDER_PAN, SHOULDER_LIFT, ELBOW_FLEX, WRIST_FLEX, WRIST_ROLL, GRIPPER
    };

    // Keyboard bindings: (positive key, negative key) per joint
    // shoulder_pan : Q/A   shoulder_lift: W/S   elbow_flex: E/D
    // wrist_flex   : R/F   wrist_roll   : T/G   gripper   : Y/H
    private static readonly (KeyCode pos, KeyCode neg, string joint)[] KeyBindings = {
        (KeyCode.Q, KeyCode.A, SHOULDER_PAN),
        (KeyCode.W, KeyCode.S, SHOULDER_LIFT),
        (KeyCode.E, KeyCode.D, ELBOW_FLEX),
        (KeyCode.R, KeyCode.F, WRIST_FLEX),
        (KeyCode.T, KeyCode.G, WRIST_ROLL),
        (KeyCode.Y, KeyCode.H, GRIPPER),
    };

    [Header("Keyboard Control")]
    [SerializeField] private bool enableKeyboardControl = true;

    // -------------------------------------------------------------------------
    // Runtime state
    // -------------------------------------------------------------------------

    private TcpClient    client;
    private NetworkStream stream;
    private StreamReader  streamReader;
    private CancellationTokenSource cts;

    private readonly ConcurrentQueue<float[]> receivedQueue = new ConcurrentQueue<float[]>();

    // Active continuous commands: jointName → dir (+1 / -1)
    private readonly Dictionary<string, int> activeCommands = new Dictionary<string, int>();
    private float nextSendTime;
    private bool  isConnecting;

    // Captured at Start() from actual joint transforms — used as euler base in ApplyPoseToRobot
    private readonly Vector3[] capturedEulerBase = new Vector3[6];

    /// <summary>Fired on the main thread each time a pose update arrives from the server.</summary>
    public event Action<Dictionary<string, float>> PoseReceived;

    public bool IsConnected => client != null && client.Connected;

    // -------------------------------------------------------------------------
    // Unity lifecycle
    // -------------------------------------------------------------------------

    private async void Start()
    {
        // Capture actual initial euler angles from each joint transform
        for (int i = 0; i < capturedEulerBase.Length; i++)
        {
            Transform joint = GetDriveNode(i);
            capturedEulerBase[i] = joint != null ? joint.localEulerAngles : Vector3.zero;
        }

        if (connectOnStart)
            await ConnectAsync();
    }

    private void Update()
    {
        // Only use the latest pose — drain queue and keep last to avoid stuttering
        float[] latestPose = null;
        while (receivedQueue.TryDequeue(out float[] pose))
            latestPose = pose;

        if (latestPose != null)
        {
            ApplyPoseToRobot(latestPose);

            var named = new Dictionary<string, float>();
            for (int i = 0; i < JointNames.Length && i < latestPose.Length; i++)
                named[JointNames[i]] = latestPose[i];

            var sb = new StringBuilder("[Pose] ");
            foreach (var kv in named)
                sb.Append($"{kv.Key}={kv.Value:F1}  ");
            Debug.Log(sb.ToString());

            PoseReceived?.Invoke(named);
        }

        // Poll keyboard and update activeCommands
        if (enableKeyboardControl)
        {
            foreach (var (pos, neg, joint) in KeyBindings)
            {
                bool pressingPos = Input.GetKey(pos);
                bool pressingNeg = Input.GetKey(neg);

                if (pressingPos && !pressingNeg)
                    activeCommands[joint] = 1;
                else if (pressingNeg && !pressingPos)
                    activeCommands[joint] = -1;
                else
                    activeCommands.Remove(joint);
            }
        }

        // Send active commands at fixed rate
        if (activeCommands.Count > 0 && Time.time >= nextSendTime)
        {
            foreach (var kv in activeCommands)
                _ = SendJointCommandAsync(kv.Key, kv.Value);

            nextSendTime = Time.time + 1f / Mathf.Max(sendRateHz, 1f);
        }
    }

    private void OnDestroy() => Disconnect();

    // -------------------------------------------------------------------------
    // Public API
    // -------------------------------------------------------------------------

    /// <summary>Start sending a continuous command for a joint (call on button press).</summary>
    public void StartCommand(string jointName, int dir)
    {
        if (dir != 1 && dir != -1) return;
        activeCommands[jointName] = dir;
        nextSendTime = 0f; // send immediately on next Update
    }

    /// <summary>Stop sending commands for a joint (call on button release).</summary>
    public void StopCommand(string jointName)
    {
        activeCommands.Remove(jointName);
    }

    /// <summary>Stop all active commands.</summary>
    public void StopAllCommands() => activeCommands.Clear();

    /// <summary>Send a single one-shot joint command.</summary>
    public Task SendJointCommandAsync(string jointName, int dir)
    {
        if (!IsConnected || stream == null) return Task.CompletedTask;
        string json = $"{{\"joint\":\"{jointName}\",\"dir\":{dir}}}\n";
        return SendRawAsync(json);
    }

    public async Task ConnectAsync()
    {
        if (IsConnected || isConnecting) return;
        isConnecting = true;
        try
        {
            var newClient = new TcpClient();
            await newClient.ConnectAsync(serverIp, serverPort);

            var newCts = new CancellationTokenSource();
            client       = newClient;
            stream       = newClient.GetStream();
            streamReader = new StreamReader(stream, Encoding.UTF8);
            cts          = newCts;

            _ = Task.Run(() => ReceiveLoopAsync(newCts.Token));
            Debug.Log($"[NewTcpController] Connected to {serverIp}:{serverPort}");
        }
        catch (Exception ex)
        {
            Debug.LogError($"[NewTcpController] Connect failed: {ex.Message}");
            Disconnect();
        }
        finally { isConnecting = false; }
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
            cts = null; streamReader = null; stream = null; client = null;
            isConnecting = false;
            activeCommands.Clear();
        }
    }

    // -------------------------------------------------------------------------
    // Internal
    // -------------------------------------------------------------------------

    private async Task SendRawAsync(string json)
    {
        try
        {
            byte[] bytes = Encoding.UTF8.GetBytes(json);
            await stream.WriteAsync(bytes, 0, bytes.Length);
            await stream.FlushAsync();
        }
        catch (Exception ex)
        {
            Debug.LogError($"[NewTcpController] Send failed: {ex.Message}");
            Disconnect();
        }
    }

    private async Task ReceiveLoopAsync(CancellationToken token)
    {
        try
        {
            while (!token.IsCancellationRequested && IsConnected)
            {
                string line = await streamReader.ReadLineAsync();
                if (string.IsNullOrWhiteSpace(line)) continue;

                if (TryParsePoseJson(line, out float[] pose))
                    receivedQueue.Enqueue(pose);
                else
                    Debug.LogWarning($"[NewTcpController] Cannot parse: {line}");
            }
        }
        catch (OperationCanceledException) { }
        catch (Exception ex)
        {
            if (!token.IsCancellationRequested)
                Debug.LogError($"[NewTcpController] Receive error: {ex.Message}");
        }
    }

    /// <summary>
    /// Parse {"shoulder_pan":0.4,"shoulder_lift":-97.7,...} into a float[6] array
    /// ordered by JointNames.
    /// </summary>
    private static bool TryParsePoseJson(string text, out float[] values)
    {
        values = new float[JointNames.Length];
        try
        {
            // Minimal parser: find each key and read its value
            for (int i = 0; i < JointNames.Length; i++)
            {
                string key = $"\"{JointNames[i]}\"";
                int keyIdx = text.IndexOf(key, StringComparison.Ordinal);
                if (keyIdx < 0) return false;

                int colon = text.IndexOf(':', keyIdx + key.Length);
                if (colon < 0) return false;

                int start = colon + 1;
                while (start < text.Length && (text[start] == ' ' || text[start] == '\t')) start++;

                int end = start;
                while (end < text.Length && text[end] != ',' && text[end] != '}') end++;

                string numStr = text.Substring(start, end - start).Trim();
                if (!float.TryParse(numStr,
                    System.Globalization.NumberStyles.Float,
                    System.Globalization.CultureInfo.InvariantCulture,
                    out values[i]))
                    return false;
            }
            return true;
        }
        catch { return false; }
    }

    private void ApplyPoseToRobot(float[] poseArray)
    {
        for (int i = 0; i < JointNames.Length; i++)
        {
            Transform joint = GetDriveNode(i);
            if (joint == null) continue;

            float offset = i < poseOffset.Length ? poseOffset[i] : 0f;
            float angle  = poseArray[i] - offset;
            if (i < InvertJoint.Length && InvertJoint[i]) angle = -angle;

            Vector3 euler = capturedEulerBase[i];
            switch (i < ControlledComponents.Length ? ControlledComponents[i] : EulerComponent.Y)
            {
                case EulerComponent.X: euler.x = angle; break;
                case EulerComponent.Y: euler.y = angle; break;
                default:               euler.z = angle; break;
            }
            joint.localEulerAngles = euler;
        }
    }

    private Transform GetDriveNode(int i)
    {
        if (i < jointDriveNodes.Length && jointDriveNodes[i] != null) return jointDriveNodes[i];
        if (i < robotJoints.Length)                                    return robotJoints[i];
        return null;
    }
}
