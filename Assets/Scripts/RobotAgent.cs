using System;
using System.IO;
using UnityEngine;
using Unity.MLAgents;
using Unity.MLAgents.Sensors;
using Unity.MLAgents.Actuators;

/// <summary>
/// ML-Agents Agent for SO-101 reach task (5 DOF, gripper excluded).
/// Observations : 5 joint angles + end-effector pos + target pos + distance = 12
/// Actions      : 5 continuous joint angle deltas
/// </summary>
public class RobotAgent : Agent
{
    private const int JointCount = 5;

    // Joint limits in Unity virtual space = real robot limits minus poseOffset
    // poseOffset = {0, 90, 90, -90, -180, 0}
    // realAngle = currentAngles[i] + poseOffset[i]
    // => currentAngles[i] range = (realMin - offset, realMax - offset)
    //
    // joint0 shoulder_pan:  real(-100,100) offset=0   => virtual(-100, 100)
    // joint1 shoulder_lift: real(-100,100) offset=90  => virtual(-190,  10)
    // joint2 elbow_flex:    real(-100,100) offset=90  => virtual(-190,  10)
    // joint3 wrist_flex:    real(-100,100) offset=-90 => virtual( -10, 190)
    // joint4 wrist_roll:    real(-150,150) offset=-180=> virtual(  30, 330) => NormalizeSigned => (-150, 150) but offset makes this tricky
    //
    // Actually RobotAgent.currentAngles are set directly without poseOffset (agent controls virtual model).
    // The poseOffset only applies when TcpController mirrors real→virtual.
    // In sim-only training, currentAngles[i] IS the virtual joint angle (relative to initialEulerAngles).
    // For deployment: cmd sent = currentAngles[i] directly (RobotAgent line 182), NOT adding poseOffset.
    // TcpController.SendArrayAsync sends raw degree values the real robot expects.
    // Real robot uses its own internal mapping; the poseOffset in TcpController is for display mirroring only.
    // Therefore: currentAngles[i] limits = real robot limits directly.
    private static readonly float[] DefaultJointMin = { -100f, -100f, -100f, -90f,   0f };
    private static readonly float[] DefaultJointMax = {  100f,    0f,    0f,  90f, 360f };

    private float GetJointMin(int i) =>
        jointMin != null && i < jointMin.Length ? jointMin[i] : DefaultJointMin[i];
    private float GetJointMax(int i) =>
        jointMax != null && i < jointMax.Length ? jointMax[i] : DefaultJointMax[i];

    [Header("Joints (shoulder_pan ~ wrist_roll)")]
    [SerializeField] private Transform[] joints = new Transform[JointCount];

    [Header("References")]
    [SerializeField] private Transform endEffector;
    [SerializeField] private Transform target;

    [Header("Joint Limits (degrees)")]
    [SerializeField] private float[] jointMin = { -100f, -100f, -100f, -90f,   0f };
    [SerializeField] private float[] jointMax = {  100f,    0f,    0f,  90f, 360f };

    [Header("Settings")]
    [SerializeField] private float maxJointSpeed = 90f;
    [SerializeField] private float successDistance = 0.03f;
    [SerializeField] private bool randomizeTarget = true;
    [SerializeField] private Vector3 targetRangeMin = new Vector3(-0.15f,  0.10f, 0.10f);
    [SerializeField] private Vector3 targetRangeMax = new Vector3( 0.15f,  0.35f, 0.30f);
    [SerializeField] private float smoothnessPenaltyWeight = 0.05f;

    // Deployment: when true the agent sends commands to the real robot via TcpController
    // and reads observations from the mirrored virtual transforms (driven by TCP feedback).
    [Header("Deployment")]
    [SerializeField] private bool deployToRealRobot = false;
    [SerializeField] private TcpController tcpController;

    [Header("Logging")]
    [SerializeField] private bool enableLogging = true;
    [SerializeField] private string logDirectory = "Logs/Trajectories";

    // Use quaternions to avoid Euler gimbal lock / axis contamination
    private readonly Quaternion[] initialRotations = new Quaternion[JointCount];
    private readonly Vector3[] initialEulerAngles = new Vector3[JointCount];
    private readonly float[] currentAngles = new float[JointCount];
    private readonly float[] previousActionValues = new float[JointCount];

    // shoulder_pan(Y), shoulder_lift(X), elbow_flex(Y), wrist_flex(Y), wrist_roll(X)
    private enum EulerComponent { X, Y, Z }
    private static readonly EulerComponent[] ControlledComponents =
    {
        EulerComponent.Y, EulerComponent.X, EulerComponent.Y, EulerComponent.Y, EulerComponent.X
    };
    // Axes used only for ReadAngle swing-twist extraction
    private static readonly Vector3[] JointAxes =
    {
        Vector3.up, Vector3.right, Vector3.up, Vector3.up, Vector3.right
    };

    private StreamWriter logWriter;
    private int episodeCount;
    private int stepCount;
    private float episodeReward;

    // -------------------------------------------------------------------------
    // Agent lifecycle
    // -------------------------------------------------------------------------

    public override void Initialize()
    {
        if (joints != null)
            for (int i = 0; i < JointCount && i < joints.Length; i++)
                if (joints[i] != null)
                {
                    initialRotations[i]   = joints[i].localRotation;
                    initialEulerAngles[i] = joints[i].localEulerAngles;
                }

        if (enableLogging)
        {
            try { InitLog(); }
            catch (Exception e) { Debug.LogWarning($"[RobotAgent] InitLog failed (logging disabled): {e.Message}"); enableLogging = false; }
        }
    }

    public override void OnEpisodeBegin()
    {
        episodeCount++;
        stepCount = 0;
        episodeReward = 0f;
        Array.Clear(previousActionValues, 0, JointCount);

        if (deployToRealRobot)
        {
            // Sync currentAngles from real robot state (transforms driven by TCP feedback)
            for (int i = 0; i < JointCount; i++)
                currentAngles[i] = ReadAngle(i);
        }
        else
        {
            for (int i = 0; i < JointCount; i++)
            {
                currentAngles[i] = 0f;
                ApplyAngle(i, 0f);
            }
        }

        if (randomizeTarget && target != null)
        {
            target.localPosition = new Vector3(
                UnityEngine.Random.Range(targetRangeMin.x, targetRangeMax.x),
                UnityEngine.Random.Range(targetRangeMin.y, targetRangeMax.y),
                UnityEngine.Random.Range(targetRangeMin.z, targetRangeMax.z)
            );
        }
    }

    // -------------------------------------------------------------------------
    // Observations (total: 12)
    // -------------------------------------------------------------------------

    public override void CollectObservations(VectorSensor sensor)
    {
        for (int i = 0; i < JointCount; i++)
        {
            float min = GetJointMin(i);
            float max = GetJointMax(i);
            float range = max - min;
            // Use currentAngles (already clamped) instead of ReadAngle to avoid
            // swing-twist decomposition returning values outside [min, max].
            float normalized = range > 0f ? (currentAngles[i] - min) / range * 2f - 1f : 0f;
            sensor.AddObservation(normalized);
        }

        sensor.AddObservation(endEffector != null ? endEffector.position : Vector3.zero);
        sensor.AddObservation(target != null ? target.position : Vector3.zero);

        float dist = endEffector != null && target != null
            ? Vector3.Distance(endEffector.position, target.position) : 1f;
        sensor.AddObservation(dist);
    }

    // -------------------------------------------------------------------------
    // Actions
    // -------------------------------------------------------------------------

    public override void OnActionReceived(ActionBuffers actions)
    {
        stepCount++;

        // In real mode: re-sync currentAngles from actual transforms before applying delta,
        // so accumulated drift between commanded and actual angles doesn't compound.
        if (deployToRealRobot)
            for (int i = 0; i < JointCount; i++)
                currentAngles[i] = ReadAngle(i);

        var actionValues = new float[JointCount];
        for (int i = 0; i < JointCount; i++)
        {
            actionValues[i] = actions.ContinuousActions[i];
            float delta = actionValues[i] * maxJointSpeed * Time.fixedDeltaTime;
            currentAngles[i] = Mathf.Clamp(currentAngles[i] + delta, GetJointMin(i), GetJointMax(i));

            if (!deployToRealRobot)
                ApplyAngle(i, currentAngles[i]);
        }

        // Smoothness penalty: penalize large changes in action between consecutive steps
        // float jerk = 0f;
        // for (int i = 0; i < JointCount; i++)
        //     jerk += (actionValues[i] - previousActionValues[i]) * (actionValues[i] - previousActionValues[i]);
        Array.Copy(actionValues, previousActionValues, JointCount);

        // Real deployment: send absolute target angles to real robot.
        // Conversion: realAngle == currentAngles[i] because TcpController's poseOffset
        // and jointEulerBase cancel out (verified against TcpController.ApplyPoseToRobot).
        if (deployToRealRobot && tcpController != null)
        {
            var cmd = new int[6];
            for (int i = 0; i < JointCount; i++)
                cmd[i] = Mathf.RoundToInt(currentAngles[i]);
            cmd[5] = 1; // aiMode flag
            _ = tcpController.SendArrayAsync(cmd);
        }

        if (endEffector == null || target == null) return;

        float distance = Vector3.Distance(endEffector.position, target.position);
        float reward = -distance * 0.1f;
        // reward -= smoothnessPenaltyWeight * jerk;
        reward -= 0.001f; // time penalty: encourage faster reaching
        bool success = distance < successDistance;
        if (success) reward += 5f;

        AddReward(reward);
        episodeReward += reward;

        if (enableLogging) LogStep(actionValues, distance, reward, success);
        if (success) EndEpisode();
    }

    public override void Heuristic(in ActionBuffers actionsOut)
    {
        var ca = actionsOut.ContinuousActions;
        ca[0] = GetAxis(KeyCode.Q, KeyCode.A);
        ca[1] = GetAxis(KeyCode.W, KeyCode.S);
        ca[2] = GetAxis(KeyCode.E, KeyCode.D);
        ca[3] = GetAxis(KeyCode.R, KeyCode.F);
        ca[4] = GetAxis(KeyCode.T, KeyCode.G);
    }

    private void OnDestroy() => logWriter?.Close();

    // -------------------------------------------------------------------------
    // Logging
    // -------------------------------------------------------------------------

    private void InitLog()
    {
        string dir = Path.Combine(Application.dataPath, "..", logDirectory);
        Directory.CreateDirectory(dir);
        string mode = deployToRealRobot ? "real" : "sim";
        string path = Path.Combine(dir, $"trajectory_{mode}_{DateTime.Now:yyyyMMdd_HHmmss}.csv");
        logWriter = new StreamWriter(path, false);
        logWriter.WriteLine(
            "episode,step,mode," +
            "j0,j1,j2,j3,j4," +
            "a0,a1,a2,a3,a4," +
            "ee_x,ee_y,ee_z,tgt_x,tgt_y,tgt_z," +
            "distance,reward,ep_reward,success");
        logWriter.Flush();
    }

    private void LogStep(float[] a, float distance, float reward, bool success)
    {
        if (logWriter == null) return;
        string mode = deployToRealRobot ? "real" : "sim";
        Vector3 ee  = endEffector != null ? endEffector.position : Vector3.zero;
        Vector3 tgt = target      != null ? target.position      : Vector3.zero;
        logWriter.WriteLine(
            $"{episodeCount},{stepCount},{mode}," +
            $"{currentAngles[0]:F2},{currentAngles[1]:F2},{currentAngles[2]:F2}," +
            $"{currentAngles[3]:F2},{currentAngles[4]:F2}," +
            $"{a[0]:F3},{a[1]:F3},{a[2]:F3},{a[3]:F3},{a[4]:F3}," +
            $"{ee.x:F4},{ee.y:F4},{ee.z:F4}," +
            $"{tgt.x:F4},{tgt.y:F4},{tgt.z:F4}," +
            $"{distance:F4},{reward:F4},{episodeReward:F4},{(success ? 1 : 0)}");
        logWriter.Flush();
    }

    // -------------------------------------------------------------------------
    // Helpers
    // -------------------------------------------------------------------------

    private void ApplyAngle(int i, float angleDeg)
    {
        if (joints == null || i >= joints.Length || joints[i] == null) return;
        // angleDeg is relative to initial position; add it to the initial Euler component
        Vector3 euler = initialEulerAngles[i];
        switch (ControlledComponents[i])
        {
            case EulerComponent.X: euler.x += angleDeg; break;
            case EulerComponent.Y: euler.y += angleDeg; break;
            default:               euler.z += angleDeg; break;
        }
        joints[i].localRotation = Quaternion.Euler(euler);
    }

    private float ReadAngle(int i)
    {
        if (joints == null || i >= joints.Length || joints[i] == null) return 0f;
        Quaternion delta = Quaternion.Inverse(initialRotations[i]) * joints[i].localRotation;
        return ExtractAngleAroundAxis(delta, JointAxes[i]);
    }

    // Swing-twist decomposition: extract the rotation component around a single axis
    private static float ExtractAngleAroundAxis(Quaternion q, Vector3 axis)
    {
        Vector3 qv = new Vector3(q.x, q.y, q.z);
        Vector3 projected = Vector3.Dot(qv, axis) * axis;
        var twist = new Quaternion(projected.x, projected.y, projected.z, q.w);
        if (twist.x == 0f && twist.y == 0f && twist.z == 0f && twist.w == 0f)
            return 0f;
        twist = Quaternion.Normalize(twist);
        twist.ToAngleAxis(out float angle, out Vector3 twistAxis);
        if (Vector3.Dot(twistAxis, axis) < 0f) angle = -angle;
        return angle;
    }

    private static float GetAxis(KeyCode pos, KeyCode neg)
        => Input.GetKey(pos) ? 1f : Input.GetKey(neg) ? -1f : 0f;
}
