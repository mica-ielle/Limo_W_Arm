
using System;
using UnityEngine;
using Unity.Robotics.ROSTCPConnector;
using RosMessageTypes.Geometry;
using RosMessageTypes.Nav;
using RosMessageTypes.MycobotInterfaces;
using RosMessageTypes.Sensor;

public class RosLimoBidirectional : MonoBehaviour
{
    // =====================================================
    // ROS
    // =====================================================

    [Header("ROS - LIMO")]
    public string cmdVelTopic = "/cmd_vel";
    public string odomTopic = "/wheel/odom";

    [Header("ROS - MYCOBOT")]
    public string getCoordsService = "/get_coords";
    public string setAnglesService = "/set_angles";
    public string setCoordsService = "/set_coords";
    public string gripperService = "/set_gripper";
    public string jointStatesTopic = "/joint_states";

    private ROSConnection ros;

    // =====================================================
    // MODES
    // =====================================================

    [Header("MODES")]
    public bool enableUnityToRobot = false;
    public bool enableLimoKeyboard = true;
    public bool enableArmKeyboard = true;
    public bool publishStopOnDisable = true;

    private bool limoCommandWasSent;

    // =====================================================
    // LIMO
    // =====================================================

    [Header("LIMO - RACINE UNITY")]
    public Transform limoRoot;
    public ArticulationBody limoRootBody;

    [Header("LIMO - SYNCHRONISATION")]
    public float positionScale = 1f;
    public bool invertYaw = false;

    public bool smoothMotion = false;
    [Min(0.1f)] public float positionLerpSpeed = 12f;
    [Min(0.1f)] public float rotationLerpSpeed = 12f;

    private Vector3 initialUnityPosition;
    private Quaternion initialUnityRotation;

    private Vector3 initialRosPosition;
    private float initialRosYaw;

    private Vector3 targetUnityPosition;
    private Quaternion targetUnityRotation;

    private Vector3 latestRosPosition;
    private float latestRosYaw;

    private bool receivedFirstOdom;
    private bool hasPendingPose;

    private int odomMessageCount;
    private float nextOdomLogTime;

    [Header("LIMO - COMMANDES")]
    public float linearSpeed = 0.5f;
    public float angularSpeed = 1f;

    // =====================================================
    // MYCOBOT
    // =====================================================

    [Header("MYCOBOT - ARTICULATIONS J1 A J6")]
    public ArticulationBody[] armJoints = new ArticulationBody[6];
    public Transform armRoot;

    [Header("MYCOBOT - CONFIGURATION VISUELLE")]
    public float angleMultiplier = 1f;

    public bool[] invertJoint = new bool[6];
    public float[] jointOffset = new float[6];

    [Header("MYCOBOT - MOTEURS")]
    public float armStiffness = 10000f;
    public float armDamping = 100f;
    public float armForceLimit = 1000f;

    private readonly float[] currentAngles = new float[6];

    private bool armInitialized;
    private bool receivedFirstAngles;

    private int jointStateMessageCount;

    // =====================================================
    // COORDONNEES MYCOBOT
    // =====================================================

    [Header("MYCOBOT - COORDONNEES")]
    public bool autoReadCoords = false;
    [Min(0.2f)] public float coordReadInterval = 1f;

    public float coordX = 150f;
    public float coordY = 0f;
    public float coordZ = 150f;

    public float coordRX = 0f;
    public float coordRY = 0f;
    public float coordRZ = 0f;

    [Range(1, 100)] public int coordSpeed = 30;
    public int coordModel = 0;

    private float nextCoordReadTime;
    private bool coordsReadPending;
    private bool coordsRequestPending;

    // =====================================================
    // COMMANDES ARTICULATIONS
    // =====================================================

    [Header("MYCOBOT - COMMANDES")]
    public float jointStep = 5f;
    [Range(1, 100)] public int angleCommandSpeed = 30;

    private readonly float[] pendingJointDeltas = new float[6];

    private bool pendingResetToZero;
    private bool angleRequestPending;

    // =====================================================
    // PINCE
    // =====================================================

    [Header("MYCOBOT - PINCE")]
    public bool gripperOpenStatus = true;

    private bool gripperRequestPending;

    // =====================================================
    // DIAGNOSTIC
    // =====================================================

    [Header("DIAGNOSTIC")]
    public bool showDebugLogs = true;
    public bool showRuntimeInformation = true;

    private string angleReadStatus = "INITIALISATION";

    // =====================================================
    // START
    // =====================================================

    private void Start()
    {
        InitializeLimo();
        InitializeArm();

        ros = ROSConnection.GetOrCreateInstance();

        if (ros == null)
        {
            Debug.LogError("[ROS] ROSConnection indisponible.");
            enabled = false;
            return;
        }

        ros.Subscribe<OdometryMsg>(
            odomTopic,
            ReceiveOdometry
        );

        ros.RegisterPublisher<TwistMsg>(cmdVelTopic);

        ros.Subscribe<JointStateMsg>(
            jointStatesTopic,
            ReceiveJointStates
        );

        ros.RegisterRosService<GetCoordsRequest, GetCoordsResponse>(
            getCoordsService
        );

        ros.RegisterRosService<SetAnglesRequest, SetAnglesResponse>(
            setAnglesService
        );

        ros.RegisterRosService<SetCoordsRequest, SetCoordsResponse>(
            setCoordsService
        );

        ros.RegisterRosService<GripperStatusRequest, GripperStatusResponse>(
            gripperService
        );

        nextCoordReadTime = Time.time + 1f;
        nextOdomLogTime = Time.time + 2f;

        angleReadStatus = "EN ATTENTE";

        Debug.Log("[ROS] RosLimoBidirectional initialisé.");
        Debug.Log("[ROS] Odométrie : " + odomTopic);
        Debug.Log("[ROS] Joint states : " + jointStatesTopic);
    }

    // =====================================================
    // INITIALISATION LIMO
    // =====================================================

    private void InitializeLimo()
    {
        if (limoRoot == null)
            limoRoot = transform;

        if (limoRootBody == null)
        {
            limoRootBody = limoRoot.GetComponent<ArticulationBody>();

            if (limoRootBody == null)
            {
                ArticulationBody[] bodies =
                    limoRoot.GetComponentsInChildren<ArticulationBody>(true);

                foreach (ArticulationBody body in bodies)
                {
                    if (body != null && body.isRoot)
                    {
                        limoRootBody = body;
                        break;
                    }
                }
            }
        }

        if (limoRootBody != null)
        {
            if (!limoRootBody.isRoot)
            {
                Debug.LogError(
                    "[LIMO] L'ArticulationBody doit être une racine."
                );

                limoRootBody = null;
            }
            else
            {
                limoRoot = limoRootBody.transform;
            }
        }

        initialUnityPosition = limoRoot.position;
        initialUnityRotation = limoRoot.rotation;

        targetUnityPosition = initialUnityPosition;
        targetUnityRotation = initialUnityRotation;

        Debug.Log(
            "[LIMO] Racine : " + limoRoot.name +
            " | ArticulationBody : " +
            (limoRootBody != null ? "OUI" : "NON")
        );
    }

    // =====================================================
    // INITIALISATION MYCOBOT
    // =====================================================

    private void InitializeArm()
    {
        armInitialized = false;

        if (armJoints == null || armJoints.Length < 6)
        {
            Debug.LogError("[MYCOBOT] Assigne J1 à J6.");
            return;
        }

        for (int i = 0; i < 6; i++)
        {
            ArticulationBody joint = armJoints[i];

            if (joint == null)
            {
                Debug.LogError($"[MYCOBOT] J{i + 1} non assignée.");
                return;
            }

            if (joint.jointType != ArticulationJointType.RevoluteJoint)
            {
                Debug.LogError($"[MYCOBOT] J{i + 1} n'est pas Revolute.");
                return;
            }

            if (armRoot != null &&
                joint.transform != armRoot &&
                !joint.transform.IsChildOf(armRoot))
            {
                Debug.LogError(
                    $"[MYCOBOT] {joint.name} n'appartient pas à Arm Root."
                );
                return;
            }

            ArticulationDrive drive = joint.xDrive;

            drive.stiffness = armStiffness;
            drive.damping = armDamping;
            drive.forceLimit = armForceLimit;

            if (joint.jointPosition.dofCount > 0)
                drive.target = joint.jointPosition[0] * Mathf.Rad2Deg;

            joint.xDrive = drive;
        }

        armInitialized = true;
        Debug.Log("[MYCOBOT] Six articulations initialisées.");
    }

    // =====================================================
    // RECEPTION ODOMETRIE
    // =====================================================

    private void ReceiveOdometry(OdometryMsg msg)
    {
        if (msg == null)
            return;

        Vector3 rosPosition = new Vector3(
            (float)msg.pose.pose.position.x,
            (float)msg.pose.pose.position.y,
            (float)msg.pose.pose.position.z
        );

        double qx = msg.pose.pose.orientation.x;
        double qy = msg.pose.pose.orientation.y;
        double qz = msg.pose.pose.orientation.z;
        double qw = msg.pose.pose.orientation.w;

        double sinYaw = 2.0 * (qw * qz + qx * qy);
        double cosYaw = 1.0 - 2.0 * (qy * qy + qz * qz);

        float rosYaw = (float)Math.Atan2(sinYaw, cosYaw);

        latestRosPosition = rosPosition;
        latestRosYaw = rosYaw;

        odomMessageCount++;

        if (!receivedFirstOdom)
        {
            initialRosPosition = rosPosition;
            initialRosYaw = rosYaw;

            receivedFirstOdom = true;

            targetUnityPosition = initialUnityPosition;
            targetUnityRotation = initialUnityRotation;

            Debug.Log(
                "[LIMO] Référence initiale enregistrée. " +
                $"ROS X={rosPosition.x:F3}, " +
                $"Y={rosPosition.y:F3}, " +
                $"Yaw={rosYaw * Mathf.Rad2Deg:F2}°"
            );

            return;
        }

        // -------------------------------------------------
        // 1. DEPLACEMENT DANS LE REPERE ODOM INITIAL
        // -------------------------------------------------

        float dx = rosPosition.x - initialRosPosition.x;
        float dy = rosPosition.y - initialRosPosition.y;

        // On ramène le déplacement dans le repère initial
        // du robot, en tenant compte de son orientation initiale.
        float c = Mathf.Cos(initialRosYaw);
        float s = Mathf.Sin(initialRosYaw);

        float localForward = dx * c + dy * s;
        float localLeft = -dx * s + dy * c;

        // ROS : X avant, Y gauche
        // Unity : Z avant, X droite
        Vector3 unityDelta = new Vector3(
            -localLeft,
            0f,
            localForward
        );

        targetUnityPosition =
            initialUnityPosition +
            initialUnityRotation * (unityDelta * positionScale);

        // -------------------------------------------------
        // 2. ROTATION ROS -> UNITY
        // -------------------------------------------------

        float deltaYaw = Mathf.DeltaAngle(
            initialRosYaw * Mathf.Rad2Deg,
            rosYaw * Mathf.Rad2Deg
        );

        float unityYaw = invertYaw ? deltaYaw : -deltaYaw;

        targetUnityRotation =
            Quaternion.AngleAxis(unityYaw, Vector3.up) *
            initialUnityRotation;

        hasPendingPose = true;

        if (showDebugLogs && odomMessageCount % 20 == 0)
        {
            Debug.Log(
                "[LIMO ODOM] " +
                $"ROS dx={dx:F3}, dy={dy:F3} | " +
                $"Avant={localForward:F3}, Gauche={localLeft:F3} | " +
                $"Yaw ROS={rosYaw * Mathf.Rad2Deg:F2}° | " +
                $"Delta Unity={unityYaw:F2}°"
            );
        }
    }

    // =====================================================
    // APPLICATION DE LA POSE
    // =====================================================

    private void FixedUpdate()
    {
        if (!receivedFirstOdom || !hasPendingPose || limoRoot == null)
            return;

        Vector3 nextPosition;
        Quaternion nextRotation;

        if (smoothMotion)
        {
            float p = 1f - Mathf.Exp(
                -positionLerpSpeed * Time.fixedDeltaTime
            );

            float r = 1f - Mathf.Exp(
                -rotationLerpSpeed * Time.fixedDeltaTime
            );

            nextPosition = Vector3.Lerp(
                limoRoot.position,
                targetUnityPosition,
                p
            );

            nextRotation = Quaternion.Slerp(
                limoRoot.rotation,
                targetUnityRotation,
                r
            );
        }
        else
        {
            nextPosition = targetUnityPosition;
            nextRotation = targetUnityRotation;
        }

        if (limoRootBody != null && limoRootBody.isRoot)
        {
            limoRootBody.TeleportRoot(
                nextPosition,
                nextRotation
            );
        }
        else
        {
            limoRoot.SetPositionAndRotation(
                nextPosition,
                nextRotation
            );
        }
    }

    // =====================================================
    // COMMANDES LIMO
    // =====================================================

    private void HandleLimoKeyboard()
    {
        float linear = 0f;
        float angular = 0f;

        if (Input.GetKey(KeyCode.Z) || Input.GetKey(KeyCode.W))
            linear = linearSpeed;

        if (Input.GetKey(KeyCode.S))
            linear = -linearSpeed;

        if (Input.GetKey(KeyCode.Q) || Input.GetKey(KeyCode.A))
            angular = angularSpeed;

        if (Input.GetKey(KeyCode.D))
            angular = -angularSpeed;

        TwistMsg command = new TwistMsg();

        command.linear.x = linear;
        command.angular.z = angular;

        ros.Publish(cmdVelTopic, command);
        limoCommandWasSent = true;
    }

    // =====================================================
    // COMMANDES MYCOBOT
    // =====================================================

    private void HandleMyCobotKeyboard()
    {
        if (Input.GetKeyDown(KeyCode.M)) ChangeJoint(0);
        if (Input.GetKeyDown(KeyCode.L)) ChangeJoint(1);
        if (Input.GetKeyDown(KeyCode.K)) ChangeJoint(2);
        if (Input.GetKeyDown(KeyCode.J)) ChangeJoint(3);
        if (Input.GetKeyDown(KeyCode.H)) ChangeJoint(4);
        if (Input.GetKeyDown(KeyCode.G)) ChangeJoint(5);

        if (Input.GetKeyDown(KeyCode.O)) SetGripper(true);
        if (Input.GetKeyDown(KeyCode.P)) SetGripper(false);

        if (Input.GetKeyDown(KeyCode.C))
            ResetAllJointsToZero();
    }

    private void ChangeJoint(int index)
    {
        if (!enableUnityToRobot ||
            index < 0 || index >= 6 ||
            pendingResetToZero)
            return;

        float increment = jointStep;

        if (Input.GetKey(KeyCode.LeftShift) ||
            Input.GetKey(KeyCode.RightShift))
            increment = -increment;

        if (angleRequestPending)
        {
            pendingJointDeltas[index] += increment;
            return;
        }

        currentAngles[index] += increment;

        ApplyAnglesToUnity();
        SendAngles();
    }

    private void ApplyPendingJointDeltas()
    {
        bool changed = false;

        for (int i = 0; i < 6; i++)
        {
            if (Mathf.Abs(pendingJointDeltas[i]) < 0.0001f)
                continue;

            currentAngles[i] += pendingJointDeltas[i];
            pendingJointDeltas[i] = 0f;
            changed = true;
        }

        if (changed)
        {
            ApplyAnglesToUnity();
            SendAngles();
        }
    }

    public void ResetAllJointsToZero()
    {
        if (ros == null || !enableUnityToRobot)
            return;

        pendingResetToZero = true;

        for (int i = 0; i < 6; i++)
            pendingJointDeltas[i] = 0f;

        if (!angleRequestPending)
            SendZeroAnglesNow();
    }

    private void SendZeroAnglesNow()
    {
        if (!pendingResetToZero || angleRequestPending)
            return;

        for (int i = 0; i < 6; i++)
            currentAngles[i] = 0f;

        receivedFirstAngles = true;
        ApplyAnglesToUnity();

        pendingResetToZero = false;
        SendAngles();
    }

    // =====================================================
    // ENVOI ANGLES
    // =====================================================

    public void SendAngles()
    {
        if (ros == null ||
            !enableUnityToRobot ||
            angleRequestPending)
            return;

        angleRequestPending = true;

        SetAnglesRequest request = new SetAnglesRequest(
            currentAngles[0],
            currentAngles[1],
            currentAngles[2],
            currentAngles[3],
            currentAngles[4],
            currentAngles[5],
            (sbyte)Mathf.Clamp(angleCommandSpeed, 1, 100)
        );

        ros.SendServiceMessage<SetAnglesResponse>(
            setAnglesService,
            request,
            response =>
            {
                angleRequestPending = false;

                if (response == null)
                {
                    Debug.LogError("[MYCOBOT] Réponse SetAngles vide.");

                    if (pendingResetToZero)
                        SendZeroAnglesNow();

                    return;
                }

                if (showDebugLogs)
                    Debug.Log("[MYCOBOT] SetAngles flag = " + response.flag);

                if (pendingResetToZero)
                    SendZeroAnglesNow();
                else
                    ApplyPendingJointDeltas();
            }
        );
    }

    // =====================================================
    // RECEPTION JOINT STATES
    // =====================================================

    private void ReceiveJointStates(JointStateMsg msg)
    {
        if (msg == null || msg.position == null ||
            msg.position.Length < 6)
            return;

        for (int i = 0; i < 6; i++)
            currentAngles[i] = (float)msg.position[i] * Mathf.Rad2Deg;

        receivedFirstAngles = true;
        jointStateMessageCount++;

        angleReadStatus = "LECTURE ACTIVE";

        ApplyAnglesToUnity();
    }

    private void ApplyAnglesToUnity()
    {
        if (!armInitialized ||
            !receivedFirstAngles ||
            armJoints == null ||
            armJoints.Length < 6)
            return;

        for (int i = 0; i < 6; i++)
        {
            ArticulationBody joint = armJoints[i];

            if (joint == null)
                continue;

            float angle = currentAngles[i] * angleMultiplier;

            if (invertJoint != null &&
                invertJoint.Length > i &&
                invertJoint[i])
                angle = -angle;

            if (jointOffset != null && jointOffset.Length > i)
                angle += jointOffset[i];

            ArticulationDrive drive = joint.xDrive;

            drive.target = Mathf.Clamp(
                angle,
                drive.lowerLimit,
                drive.upperLimit
            );

            joint.xDrive = drive;
        }
    }

    // =====================================================
    // LECTURE COORDONNEES
    // =====================================================

    public void RequestCoords()
    {
        if (ros == null || coordsReadPending)
            return;

        coordsReadPending = true;

        ros.SendServiceMessage<GetCoordsResponse>(
            getCoordsService,
            new GetCoordsRequest(),
            response =>
            {
                coordsReadPending = false;

                if (response == null)
                {
                    Debug.LogError("[MYCOBOT] Lecture coordonnées impossible.");
                    return;
                }

                coordX = response.x;
                coordY = response.y;
                coordZ = response.z;

                coordRX = response.rx;
                coordRY = response.ry;
                coordRZ = response.rz;

                if (showDebugLogs)
                {
                    Debug.Log(
                        $"[MYCOBOT] X={coordX:F1}, Y={coordY:F1}, " +
                        $"Z={coordZ:F1}, RX={coordRX:F1}, " +
                        $"RY={coordRY:F1}, RZ={coordRZ:F1}"
                    );
                }
            }
        );
    }

    // =====================================================
    // ENVOI COORDONNEES
    // =====================================================

    public void SendCoords()
    {
        if (ros == null ||
            !enableUnityToRobot ||
            coordsRequestPending)
            return;

        coordsRequestPending = true;

        SetCoordsRequest request = new SetCoordsRequest();

        request.x = coordX;
        request.y = coordY;
        request.z = coordZ;

        request.rx = coordRX;
        request.ry = coordRY;
        request.rz = coordRZ;

        request.speed = (sbyte)Mathf.Clamp(coordSpeed, 1, 100);
        request.model = (sbyte)coordModel;

        ros.SendServiceMessage<SetCoordsResponse>(
            setCoordsService,
            request,
            response =>
            {
                coordsRequestPending = false;

                if (response == null)
                {
                    Debug.LogError("[MYCOBOT] Réponse SetCoords vide.");
                    return;
                }

                Debug.Log("[MYCOBOT] SetCoords flag = " + response.flag);
            }
        );
    }

    // =====================================================
    // PINCE
    // =====================================================

    public void SetGripper(bool open)
    {
        if (ros == null ||
            !enableUnityToRobot ||
            gripperRequestPending)
            return;

        gripperRequestPending = true;

        GripperStatusRequest request = new GripperStatusRequest();
        request.status = open;

        ros.SendServiceMessage<GripperStatusResponse>(
            gripperService,
            request,
            response =>
            {
                gripperRequestPending = false;

                if (response == null)
                {
                    Debug.LogError("[MYCOBOT] Réponse pince vide.");
                    return;
                }

                gripperOpenStatus = open;

                Debug.Log("[MYCOBOT] Gripper flag = " + response.flag);
            }
        );
    }

    // =====================================================
    // ARRET LIMO
    // =====================================================

    public void StopLimo()
    {
        if (ros == null || !enableUnityToRobot)
            return;

        ros.Publish(cmdVelTopic, new TwistMsg());
        limoCommandWasSent = false;

        Debug.Log("[LIMO] Commande d'arrêt envoyée.");
    }

    // =====================================================
    // UPDATE
    // =====================================================

    private void Update()
    {
        if (ros == null)
            return;

        if (enableUnityToRobot)
        {
            if (enableLimoKeyboard)
                HandleLimoKeyboard();

            if (enableArmKeyboard)
                HandleMyCobotKeyboard();
        }

        if (autoReadCoords && Time.time >= nextCoordReadTime)
        {
            nextCoordReadTime =
                Time.time + Mathf.Max(0.2f, coordReadInterval);

            RequestCoords();
        }

        if (Time.time >= nextOdomLogTime)
        {
            nextOdomLogTime = Time.time + 2f;

            if (odomMessageCount == 0)
            {
                Debug.LogWarning(
                    "[LIMO] Aucun message reçu sur " + odomTopic
                );
            }
            else if (showDebugLogs)
            {
                Debug.Log(
                    $"[LIMO] Odom messages={odomMessageCount} | " +
                    $"X={latestRosPosition.x:F3} | " +
                    $"Y={latestRosPosition.y:F3} | " +
                    $"Yaw={latestRosYaw * Mathf.Rad2Deg:F2}°"
                );
            }
        }
    }

    // =====================================================
    // AFFICHAGE
    // =====================================================

    private void OnGUI()
    {
        if (!showRuntimeInformation)
            return;

        GUILayout.BeginArea(
            new Rect(10, 10, 400, 450),
            GUI.skin.box
        );

        GUILayout.Label("===== LIMO - ODOMETRIE =====");

        GUILayout.Label(
            "Etat : " + (receivedFirstOdom ? "REÇUE" : "EN ATTENTE")
        );

        GUILayout.Label("Topic : " + odomTopic);
        GUILayout.Label("Messages : " + odomMessageCount);

        GUILayout.Label(
            $"ROS X={latestRosPosition.x:F3} " +
            $"Y={latestRosPosition.y:F3}"
        );

        GUILayout.Label(
            $"ROS Yaw={latestRosYaw * Mathf.Rad2Deg:F2}°"
        );

        GUILayout.Space(12);

        GUILayout.Label("===== MYCOBOT =====");
        GUILayout.Label("Topic : " + jointStatesTopic);
        GUILayout.Label("Etat : " + angleReadStatus);

        GUILayout.Label(
            "Articulations : " +
            (armInitialized ? "INITIALISEES" : "NON INITIALISEES")
        );

        GUILayout.Label(
            "Unity -> Robot : " +
            (enableUnityToRobot ? "ACTIVE" : "DESACTIVEE")
        );

        for (int i = 0; i < 6; i++)
        {
            GUILayout.Label($"J{i + 1} : {currentAngles[i]:F2}°");
        }

        GUILayout.EndArea();
    }

    // =====================================================
    // DESACTIVATION
    // =====================================================

    private void OnDisable()
    {
        if (publishStopOnDisable &&
            limoCommandWasSent &&
            enableUnityToRobot)
        {
            StopLimo();
        }
    }

    private void OnDestroy()
    {
        if (publishStopOnDisable &&
            limoCommandWasSent &&
            enableUnityToRobot)
        {
            StopLimo();
        }
    }
}
