using UnityEngine;

public class KeyboardController : MonoBehaviour
{
    private enum EulerComponent
    {
        X,
        Y,
        Z
    }

    // Y X Y Y X — shoulder_pan, shoulder_lift, elbow_flex, wrist_flex, wrist_roll
    private static readonly EulerComponent[] ControlledComponents =
    {
        EulerComponent.Y,
        EulerComponent.X,
        EulerComponent.Y,
        EulerComponent.Y,
        EulerComponent.X,
    };

    private const int JointCount = 5;

    [Header("关节配置")]
    // 拖入 5 个关节 Transform (shoulder_pan ~ wrist_roll)
    public Transform[] joints = new Transform[JointCount];

    [Header("控制设置")]
    public float rotateSpeed = 50f;
    [SerializeField] private bool logAngleChanges = true;

    private readonly Vector3[] initialEulerAngles = new Vector3[JointCount];
    private readonly float[] currentAngles = new float[JointCount];

    void Start()
    {
        for (int i = 0; i < JointCount; i++)
        {
            if (joints[i] != null)
            {
                initialEulerAngles[i] = joints[i].localEulerAngles;
                currentAngles[i] = 0f;
            }
        }
    }

    void Update()
    {
        // 关节1: Q/A, 关节2: W/S, 关节3: E/D, 关节4: R/F, 关节5: T/G
        HandleJointInput(0, KeyCode.Q, KeyCode.A);
        HandleJointInput(1, KeyCode.W, KeyCode.S);
        HandleJointInput(2, KeyCode.E, KeyCode.D);
        HandleJointInput(3, KeyCode.R, KeyCode.F);
        HandleJointInput(4, KeyCode.T, KeyCode.G);
    }

    private void HandleJointInput(int index, KeyCode posKey, KeyCode negKey)
    {
        if (index >= joints.Length || joints[index] == null) return;

        float input = 0;
        if (Input.GetKey(posKey)) input = 1;
        if (Input.GetKey(negKey)) input = -1;

        if (input != 0)
        {
            float deltaAngle = input * rotateSpeed * Time.deltaTime;
            EulerComponent component = index < ControlledComponents.Length
                ? ControlledComponents[index]
                : EulerComponent.Y;

            float baseValue = GetComponent(initialEulerAngles[index], component);
            float beforeTarget = baseValue + currentAngles[index];
            currentAngles[index] += deltaAngle;
            float afterTarget = baseValue + currentAngles[index];

            Vector3 euler = initialEulerAngles[index];
            SetComponent(ref euler, component, Normalize360(afterTarget));

            joints[index].localEulerAngles = euler;

            if (logAngleChanges)
            {
                float applied = NormalizeSigned(GetComponent(joints[index].localEulerAngles, component));
                float beforeValue = NormalizeSigned(beforeTarget);
                float afterValue = NormalizeSigned(afterTarget);

                Debug.Log(
                    $"Joint[{index + 1}] {component}: {beforeValue:F2} -> {afterValue:F2}, " +
                    $"delta={deltaAngle:F2}, accum={currentAngles[index]:F2}, " +
                    $"targetEuler=({NormalizeSigned(euler.x):F2}, {NormalizeSigned(euler.y):F2}, {NormalizeSigned(euler.z):F2}), " +
                    $"applied{component}={applied:F2}");
            }
        }
    }

    private static float GetComponent(Vector3 euler, EulerComponent component)
    {
        if (component == EulerComponent.X) return euler.x;
        if (component == EulerComponent.Y) return euler.y;
        return euler.z;
    }

    private static void SetComponent(ref Vector3 euler, EulerComponent component, float value)
    {
        if (component == EulerComponent.X)
        {
            euler.x = value;
        }
        else if (component == EulerComponent.Y)
        {
            euler.y = value;
        }
        else
        {
            euler.z = value;
        }
    }

    private static float Normalize360(float angle)
    {
        return Mathf.Repeat(angle, 360f);
    }

    private static float NormalizeSigned(float angle)
    {
        return Mathf.Repeat(angle + 180f, 360f) - 180f;
    }
}