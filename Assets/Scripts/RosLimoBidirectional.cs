
using System;
using UnityEngine;
using Unity.Robotics.ROSTCPConnector;
using RosMessageTypes.Geometry;
using RosMessageTypes.Nav;
using RosMessageTypes.MycobotInterfaces;
using RosMessageTypes.Sensor;

public class RosLimoBidirectional : MonoBehaviour
{
    public enum YawMode { Automatic, OdometryOrientation, AngularVelocity }

    // =====================================================
    // ROS
    // =====================================================

    [Header("ROS - LIMO")]
    public string cmdVelTopic = "/cmd_vel";
    public string odomTopic = "/odom";
    public string fallbackOdomTopic = "/wheel/odom";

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
    [Tooltip("À activer si le pilote fournit des vitesses valides et une pose inutilisable.")]
    public bool integrateOdometryTwist = true;
    public YawMode yawMode = YawMode.Automatic;
    [Tooltip("Gyroscope de secours. Laisser vide si le repère du capteur n'est pas aligné sur le châssis.")]
    public string imuTopic = "/imu";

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
    private double lastTwistStamp = double.NaN;
    private Vector2 integratedPosition;
    private float integratedYaw;
    private float lastOdomTime;
    private WheelRoll[] wheelRolls;

    private sealed class WheelRoll
    {
        public ArticulationBody Body;
        public bool IsLeft;
        public bool IsFront;
        public float Direction;
        public float Angle;
    }
    private bool warnedAboutOdometry;
    private string activeOdomTopic;
    private readonly YawTracker yawTracker = new YawTracker();
    private double imuYawRate;
    private double imuReceivedAt = double.NegativeInfinity;
    private float receivedPoseYaw = float.NaN;
    private double usedYawRate;
    private double usedForwardSpeed;
    private string yawSource = "Odométrie";
    private bool reportedYawFallback;

    private bool receivedFirstOdom;
    private bool hasPendingPose;

    private int odomMessageCount;
    private float nextOdomLogTime;

    [Header("LIMO - COMMANDES")]
    public float linearSpeed = 0.5f;
    public float angularSpeed = 1f;
    public bool enableMecanumStrafe;
    [Min(0f)] public float lateralSpeed = 0.3f;
    [Min(0.001f)] public float wheelTrack = 0.13f;
    [Min(0.001f)] public float wheelRadius = 0.045f;
    [Min(0.001f)] public float wheelbase = 0.20f;

    [Header("ODOMÉTRIE DES ROUES")]
    [Min(0f)] public float linearDeadband = 0.01f;
    [Min(0f)] public float angularDeadband = 0.025f;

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
        if (integrateOdometryTwist)
            InitializeWheels();
        InitializeArm();

        ros = ROSConnection.GetOrCreateInstance();

        if (ros == null)
        {
            Debug.LogError("[ROS] ROSConnection indisponible.");
            enabled = false;
            return;
        }

        string primaryTopic = odomTopic;
        string secondaryTopic = fallbackOdomTopic;
        if (!string.IsNullOrWhiteSpace(primaryTopic))
            ros.Subscribe<OdometryMsg>(primaryTopic, message => ReceiveOdometry(message, primaryTopic));
        if (!string.IsNullOrWhiteSpace(secondaryTopic) && secondaryTopic != primaryTopic)
            ros.Subscribe<OdometryMsg>(secondaryTopic, message => ReceiveOdometry(message, secondaryTopic));
        lastOdomTime = Time.unscaledTime;

        if (!integrateOdometryTwist && yawMode != YawMode.OdometryOrientation && !string.IsNullOrWhiteSpace(imuTopic))
            ros.Subscribe<ImuMsg>(imuTopic, ReceiveImu);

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

    private void InitializeWheels()
    {
        var wheels = new System.Collections.Generic.List<WheelRoll>(4);
        foreach (var body in limoRoot.GetComponentsInChildren<ArticulationBody>())
        {
            bool isLeft = body.name == "front_left_wheel_link" || body.name == "rear_left_wheel_link";
            bool isRight = body.name == "front_right_wheel_link" || body.name == "rear_right_wheel_link";
            if ((!isLeft && !isRight) || body.jointType != ArticulationJointType.RevoluteJoint)
                continue;

            Vector3 axis = body.transform.rotation * body.anchorRotation * Vector3.right;
            float alignment = Vector3.Dot(axis, limoRoot.right);
            if (Mathf.Abs(alignment) < 0.9f)
            {
                Debug.LogWarning($"[LIMO] Axe de roue inattendu pour {body.name}.", body);
                continue;
            }

            wheels.Add(new WheelRoll
            {
                Body = body,
                IsLeft = isLeft,
                IsFront = body.name.StartsWith("front_", StringComparison.Ordinal),
                Direction = Mathf.Sign(alignment),
                Angle = body.jointPosition.dofCount == 1 ? body.jointPosition[0] : 0f
            });
        }
        wheelRolls = wheels.ToArray();
        if (wheelRolls.Length != 4)
            Debug.LogWarning($"[LIMO] {wheelRolls.Length}/4 roues du châssis trouvées.", this);
    }

    private void AccumulateWheelRotation(float forward, float left, float yaw)
    {
        if (wheelRolls == null)
            return;

        float radius = Mathf.Max(wheelRadius, 0.001f);
        float effectiveTrack = enableMecanumStrafe ? wheelTrack + wheelbase : wheelTrack;
        foreach (WheelRoll wheel in wheelRolls)
        {
            float travel = LimoWheelKinematics.Travel(forward, yaw, effectiveTrack, wheel.IsLeft);
            // Rouleaux Mecanum en X : les diagonales ont la même contribution latérale.
            if (enableMecanumStrafe)
                travel += wheel.IsLeft == wheel.IsFront ? -left : left;
            wheel.Angle = (float)Math.IEEERemainder(wheel.Angle + wheel.Direction * travel / radius, 2.0 * Math.PI);
        }
    }

    private void ApplyWheelRotation()
    {
        if (wheelRolls == null)
            return;

        foreach (WheelRoll wheel in wheelRolls)
        {
            if (wheel.Body != null && wheel.Body.jointPosition.dofCount == 1)
            {
                wheel.Body.jointPosition = new ArticulationReducedSpace(wheel.Angle);
                wheel.Body.jointVelocity = new ArticulationReducedSpace(0f);
            }
        }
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

    private void ReceiveOdometry(OdometryMsg msg, string topic)
    {
        if (!isActiveAndEnabled || msg == null ||
            (activeOdomTopic != null && activeOdomTopic != topic))
            return;

        Vector3 rosPosition;
        float rosYaw;
        if (integrateOdometryTwist)
        {
            if (!TryIntegrateTwist(msg, out rosPosition, out rosYaw))
                return;
        }
        else if (!TryReadPose(msg, out rosPosition, out rosYaw))
        {
            return;
        }

        activeOdomTopic = topic;
        if (!integrateOdometryTwist)
            rosYaw = ResolveYaw(msg, rosYaw);
        else
            yawSource = "Vitesses des roues";

        latestRosPosition = rosPosition;
        latestRosYaw = rosYaw;
        lastOdomTime = Time.unscaledTime;
        warnedAboutOdometry = false;
        odomMessageCount++;

        if (!receivedFirstOdom)
        {
            initialRosPosition = rosPosition;
            initialRosYaw = rosYaw;

            receivedFirstOdom = true;

            targetUnityPosition = initialUnityPosition;
            targetUnityRotation = initialUnityRotation;

            Debug.Log(
                $"[LIMO] Référence initiale enregistrée sur {activeOdomTopic}. " +
                $"ROS X={rosPosition.x:F3}, " +
                $"Y={rosPosition.y:F3}, " +
                $"Yaw={rosYaw * Mathf.Rad2Deg:F2}°"
            );

            return;
        }

        Vector3 unityDelta = ToUnityPlanarDelta(rosPosition - initialRosPosition, initialRosYaw);
        targetUnityPosition = initialUnityPosition +
            initialUnityRotation * (unityDelta * positionScale);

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
                $"Avant={unityDelta.z:F3}, Gauche={-unityDelta.x:F3} | " +
                $"Yaw ROS={rosYaw * Mathf.Rad2Deg:F2}° | " +
                $"Delta Unity={unityYaw:F2}°"
            );
        }
    }

    internal static Vector3 ToUnityPlanarDelta(Vector3 rosDelta, float initialYaw)
    {
        float cosine = (float)Math.Cos(initialYaw);
        float sine = (float)Math.Sin(initialYaw);
        // ROS : X en avant, Y à gauche. Unity : Z en avant, X à droite.
        return new Vector3(
            sine * rosDelta.x - cosine * rosDelta.y,
            0f,
            cosine * rosDelta.x + sine * rosDelta.y
        );
    }

    private static bool TryReadPose(OdometryMsg msg, out Vector3 position, out float yaw)
    {
        position = default;
        yaw = 0f;
        var pose = msg.pose?.pose;
        if (pose?.position == null)
            return false;

        position = new Vector3((float)pose.position.x, (float)pose.position.y, 0f);
        if (!float.IsFinite(position.x) || !float.IsFinite(position.y))
            return false;

        // Un quaternion invalide ne doit pas bloquer une translation valide.
        yaw = float.NaN;
        var q = pose.orientation;
        if (q != null)
        {
            double norm = q.x * q.x + q.y * q.y + q.z * q.z + q.w * q.w;
            if (double.IsFinite(norm) && norm > 1e-12)
            {
                yaw = (float)Math.Atan2(
                    2.0 * (q.w * q.z + q.x * q.y),
                    norm - 2.0 * (q.y * q.y + q.z * q.z)
                );
            }
        }
        return true;
    }

    private void ReceiveImu(ImuMsg imu)
    {
        if (!isActiveAndEnabled || imu?.angular_velocity == null ||
            (imu.angular_velocity_covariance?.Length > 0 && imu.angular_velocity_covariance[0] == -1) ||
            !double.IsFinite(imu.angular_velocity.z))
            return;

        imuYawRate = imu.angular_velocity.z;
        imuReceivedAt = Time.realtimeSinceStartupAsDouble;
    }

    private float ResolveYaw(OdometryMsg msg, float poseYaw)
    {
        double now = Time.realtimeSinceStartupAsDouble;
        double rate = msg.twist?.twist?.angular?.z ?? 0.0;
        bool useImu = Math.Abs(rate) < YawTracker.MinAngularRate || !double.IsFinite(rate);
        useImu &= now - imuReceivedAt <= 0.25;
        if (useImu)
            rate = imuYawRate;

        receivedPoseYaw = poseYaw;
        usedYawRate = double.IsFinite(rate) ? rate : 0.0;
        double time = TryGetStamp(msg, out double stamp) ? stamp : now;
        float heading = yawTracker.Update(poseYaw, usedYawRate, time, yawMode);
        if (yawTracker.UsingRate && Math.Abs(usedYawRate) >= YawTracker.MinAngularRate)
        {
            yawSource = useImu ? "Gyroscope IMU" : "Vitesse odométrique";
            if (!reportedYawFallback && yawMode == YawMode.Automatic)
            {
                Debug.Log($"[LIMO] Rotation mesurée par {yawSource} car le cap sur {activeOdomTopic} est figé ou invalide.", this);
                reportedYawFallback = true;
            }
        }
        else if (!yawTracker.UsingRate)
        {
            yawSource = "Orientation odométrique";
        }
        return heading;
    }

    private static bool TryGetStamp(OdometryMsg msg, out double time)
    {
        time = 0.0;
        var stamp = msg.header?.stamp;
        if (stamp == null || stamp.nanosec >= 1000000000 ||
            (stamp.sec == 0 && stamp.nanosec == 0))
            return false;

        time = stamp.sec + stamp.nanosec * 1e-9;
        return true;
    }

    internal sealed class YawTracker
    {
        internal const double MinAngularRate = 0.02; // rad/s, filtre le bruit au repos
        private const double MinPoseDelta = 0.00005; // rad
        private const double MaxSampleGap = 0.5; // s
        private const double ConfirmationTime = 0.15; // s
        private const double ConfirmationAngle = 0.007; // rad

        private double lastTime = double.NaN;
        private double lastPoseYaw = double.NaN;
        private double heading;
        private double pendingAngle;
        private double pendingTime;
        internal bool UsingRate { get; private set; }

        internal float Update(double poseYaw, double rate, double time, YawMode mode)
        {
            bool validPose = double.IsFinite(poseYaw);
            if (double.IsNaN(lastTime))
                heading = validPose ? poseYaw : 0.0;

            double dt = time - lastTime;
            if (dt == 0.0 || (dt < 0.0 && dt > -MaxSampleGap))
                return (float)heading;

            lastTime = time;
            double poseDelta = validPose && double.IsFinite(lastPoseYaw)
                ? Wrap(poseYaw - lastPoseYaw)
                : 0.0;
            // Une variation plus petite que la tolérance reste cumulée dans l'écart de pose.
            if (!validPose || !double.IsFinite(lastPoseYaw) || Math.Abs(poseDelta) >= MinPoseDelta)
                lastPoseYaw = poseYaw;

            if (mode == YawMode.OdometryOrientation)
            {
                UsingRate = false;
                if (validPose)
                    heading = poseYaw;
                return (float)heading;
            }

            bool poseMoved = Math.Abs(poseDelta) >= MinPoseDelta;
            if (mode == YawMode.Automatic && poseMoved)
            {
                // Le premier saut peut rattraper une rotation déjà intégrée.
                if (!UsingRate)
                    heading = Wrap(heading + poseDelta);
                UsingRate = false;
                pendingAngle = pendingTime = 0.0;
                return (float)heading;
            }

            if (!(dt > 0.0 && dt <= MaxSampleGap) ||
                !double.IsFinite(rate) || Math.Abs(rate) < MinAngularRate)
            {
                pendingAngle = pendingTime = 0.0;
                return (float)heading;
            }

            double delta = rate * dt;
            if (UsingRate || mode == YawMode.AngularVelocity || !validPose)
            {
                UsingRate = true;
                heading = Wrap(heading + delta);
            }
            else
            {
                if (pendingAngle != 0.0 && Math.Sign(pendingAngle) != Math.Sign(delta))
                    pendingAngle = pendingTime = 0.0;

                pendingAngle += delta;
                pendingTime += dt;
                if (pendingTime >= ConfirmationTime && Math.Abs(pendingAngle) >= ConfirmationAngle)
                {
                    UsingRate = true;
                    heading = Wrap(heading + pendingAngle);
                    pendingAngle = pendingTime = 0.0;
                }
            }

            return (float)heading;
        }

        private static double Wrap(double angle) => Math.IEEERemainder(angle, 2.0 * Math.PI);
    }

    private bool TryIntegrateTwist(OdometryMsg msg, out Vector3 position, out float yaw)
    {
        position = default;
        yaw = 0f;
        var twist = msg.twist?.twist;
        if (!TryGetStamp(msg, out double time) ||
            twist?.linear == null || twist.angular == null ||
            !double.IsFinite(twist.linear.x) || (enableMecanumStrafe && !double.IsFinite(twist.linear.y)) ||
            !double.IsFinite(twist.angular.z))
            return false;

        double dt = time - lastTwistStamp;
        if (dt == 0.0 || (dt < 0.0 && dt > -0.5))
            return false;

        lastTwistStamp = time;
        usedYawRate = AboveDeadband(twist.angular.z, angularDeadband);
        usedForwardSpeed = AboveDeadband(twist.linear.x, linearDeadband);
        // Saute l'intégration au démarrage ou après une coupure de flux.
        if (dt > 0.0 && dt <= 0.5)
        {
            double yawDelta = usedYawRate * dt;
            double forward = usedForwardSpeed * dt;
            double left = enableMecanumStrafe ? AboveDeadband(twist.linear.y, linearDeadband) * dt : 0.0;
            Vector2 displacement = LimoWheelKinematics.WorldDisplacement(forward, left, integratedYaw, yawDelta);
            Vector2 nextPosition = integratedPosition + displacement;
            if (!float.IsFinite(nextPosition.x) || !float.IsFinite(nextPosition.y) || !double.IsFinite(yawDelta))
                return false;

            integratedPosition = nextPosition;
            integratedYaw = (float)Math.IEEERemainder(integratedYaw + yawDelta, 2.0 * Math.PI);
            AccumulateWheelRotation((float)forward, (float)left, (float)yawDelta);
        }

        position = new Vector3(integratedPosition.x, integratedPosition.y, 0f);
        yaw = integratedYaw;
        return true;
    }

    private static double AboveDeadband(double velocity, float threshold)
        => Math.Abs(velocity) < threshold ? 0.0 : velocity;

    // =====================================================
    // APPLICATION DE LA POSE
    // =====================================================

    private void FixedUpdate()
    {
        if (!receivedFirstOdom || !hasPendingPose || limoRoot == null)
            return;

        if (!smoothMotion)
            hasPendingPose = false;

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

        ApplyWheelRotation();
    }

    // =====================================================
    // COMMANDES LIMO
    // =====================================================

    private void HandleLimoKeyboard()
    {
        float linear = 0f;
        float angular = 0f;
        float lateral = 0f;

        if (Input.GetKey(KeyCode.Z) || Input.GetKey(KeyCode.W))
            linear += linearSpeed;

        if (Input.GetKey(KeyCode.S))
            linear -= linearSpeed;

        if (Input.GetKey(KeyCode.Q) || Input.GetKey(KeyCode.A))
            angular += angularSpeed;

        if (Input.GetKey(KeyCode.D))
            angular -= angularSpeed;

        if (enableMecanumStrafe)
        {
            if (Input.GetKey(KeyCode.LeftArrow))
                lateral += lateralSpeed;
            if (Input.GetKey(KeyCode.RightArrow))
                lateral -= lateralSpeed;
        }

        if (linear == 0f && lateral == 0f && angular == 0f)
        {
            if (limoCommandWasSent)
                StopLimo();
            return;
        }

        TwistMsg command = new TwistMsg();
        command.linear.x = linear;
        command.linear.y = lateral;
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
        if (ros == null || (!enableUnityToRobot && !limoCommandWasSent))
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

        if (enableUnityToRobot && enableLimoKeyboard)
            HandleLimoKeyboard();
        else if (limoCommandWasSent)
            StopLimo();

        if (enableUnityToRobot && enableArmKeyboard)
            HandleMyCobotKeyboard();

        if (autoReadCoords && Time.time >= nextCoordReadTime)
        {
            nextCoordReadTime =
                Time.time + Mathf.Max(0.2f, coordReadInterval);

            RequestCoords();
        }

        if (Time.time >= nextOdomLogTime)
        {
            nextOdomLogTime = Time.time + 2f;

            if (Time.unscaledTime - lastOdomTime >= 2f && !warnedAboutOdometry)
            {
                string expectedTopic = activeOdomTopic ??
                    (string.IsNullOrWhiteSpace(fallbackOdomTopic) ? odomTopic : $"{odomTopic} ou {fallbackOdomTopic}");
                Debug.LogWarning($"[LIMO] Aucune odométrie exploitable depuis 2 s sur {expectedTopic}.", this);
                warnedAboutOdometry = true;
            }
            else if (showDebugLogs && !warnedAboutOdometry && odomMessageCount > 0)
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

        GUILayout.Label("Topic : " + (activeOdomTopic ?? odomTopic));
        GUILayout.Label("Messages : " + odomMessageCount);

        GUILayout.Label(
            $"ROS X={latestRosPosition.x:F3} " +
            $"Y={latestRosPosition.y:F3}"
        );

        GUILayout.Label(
            $"Cap simulé : {latestRosYaw * Mathf.Rad2Deg:F1}°"
        );
        if (integrateOdometryTwist)
        {
            GUILayout.Label($"Vx : {usedForwardSpeed:F2} m/s | ωz : {usedYawRate:F2} rad/s");
        }
        else
        {
            string pose = float.IsFinite(receivedPoseYaw) ? $"{receivedPoseYaw * Mathf.Rad2Deg:F1}°" : "indisponible";
            GUILayout.Label($"Cap odom : {pose} | ωz : {usedYawRate:F2} rad/s");
            GUILayout.Label("Source du cap : " + yawSource);
        }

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
        if (publishStopOnDisable && limoCommandWasSent)
        {
            StopLimo();
        }
    }

    private void OnDestroy()
    {
        if (publishStopOnDisable && limoCommandWasSent)
        {
            StopLimo();
        }
    }
}
