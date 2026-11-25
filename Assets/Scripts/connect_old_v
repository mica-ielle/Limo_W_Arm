using UnityEngine;
using Unity.Robotics.ROSTCPConnector;
using RosMessageTypes.Geometry;
using RosMessageTypes.Nav;

public class RosLimoBidirectional : MonoBehaviour
{
    [Header("ROS 2")]
    public string cmdVelTopic = "/cmd_vel";
    public string odomTopic = "/odom";

    [Header("Commande Unity vers Gazebo")]
    public bool unityControlsGazebo = true;
    public float linearSpeed = 0.5f;       // m/s
    public float angularSpeed = 1.0f;      // rad/s

    [Header("Synchronisation Gazebo vers Unity")]
    public Transform limoRoot;
    public float positionScale = 1f;
    public bool invertYaw = false;
    public bool smoothMotion = false;
    public float smoothSpeed = 8f;

    [Min(0.1f)]
    public float positionLerpSpeed = 10f;

    [Min(0.1f)]
    public float rotationLerpSpeed = 10f;

    [Header("Diagnostic")]
    public bool printPositions = true;

    [Min(0.1f)]
    public float printInterval = 0.5f;

    private ROSConnection ros;

    private Vector3 initialUnityPosition;
    private Quaternion initialUnityRotation;
    private Quaternion frameAlignment;

    private bool receivedFirstOdom;
    private bool hasOdom;


    private Vector3 initialGazeboPosition;

    private Vector3 targetUnityPosition;
    private Quaternion targetUnityRotation;

    private bool hasPendingPose;


    private Vector3 latestGazeboPosition;
    private float latestGazeboYaw;
    private float initialGazeboX;
    private float initialGazeboY;
    private float initialGazeboZ;
    private float initialGazeboYaw;

    private Vector3 targetPosition;
    private Quaternion targetRotation;

    private float nextPrintTime;


    void Start()
    {
        if (limoRoot == null)
            limoRoot = transform;

        initialUnityPosition = limoRoot.position;
        initialUnityRotation = limoRoot.rotation;

        ros = ROSConnection.GetOrCreateInstance();

        ros.RegisterPublisher<TwistMsg>(cmdVelTopic);
        ros.Subscribe<OdometryMsg>(odomTopic, ReceiveOdometry);

        Debug.Log("[LIMO] Publisher actif : " + cmdVelTopic);
        Debug.Log("[LIMO] Abonnement actif : " + odomTopic);
    }

    void Update()
    {
        if (!unityControlsGazebo)
            return;

        float linear = 0f;
        float angular = 0f;

        if (Input.GetKey(KeyCode.W))
            linear = linearSpeed;

        if (Input.GetKey(KeyCode.S))
            linear = -linearSpeed;

        if (Input.GetKey(KeyCode.A))
            angular = angularSpeed;

        if (Input.GetKey(KeyCode.D))
            angular = -angularSpeed;

        TwistMsg command = new TwistMsg();

        command.linear.x = linear;
        command.angular.z = angular;

        ros.Publish(cmdVelTopic, command);
    }

    void ReceiveOdometry(OdometryMsg msg)
    {
        // Pose de Gazebo exprimée dans le repère monde de /odom.
        Vector3 gazeboPosition = new Vector3(
            (float)msg.pose.pose.position.x,
            (float)msg.pose.pose.position.y,
            (float)msg.pose.pose.position.z
        );

        double qx = msg.pose.pose.orientation.x;
        double qy = msg.pose.pose.orientation.y;
        double qz = msg.pose.pose.orientation.z;
        double qw = msg.pose.pose.orientation.w;

        // Calcul du yaw ROS, pour un robot roulant sur sol horizontal.
        double sinYaw = 2.0 * (qw * qz + qx * qy);
        double cosYaw = 1.0 - 2.0 * (qy * qy + qz * qz);

        float gazeboYaw = (float)System.Math.Atan2(
            sinYaw,
            cosYaw
        );

        latestGazeboPosition = gazeboPosition;
        latestGazeboYaw = gazeboYaw;

        if (!receivedFirstOdom)
        {
            // La première pose de Gazebo devient la référence.
            initialGazeboPosition = gazeboPosition;
            initialGazeboYaw = gazeboYaw;

            Quaternion initialConvertedRotation =
                Quaternion.Euler(
                    0f,
                    -initialGazeboYaw * Mathf.Rad2Deg,
                    0f
                );

            // Aligner le repère Gazebo avec l'orientation actuelle
            // du LIMO dans Unity, sans changer sa pose initiale.
            frameAlignment =
                initialUnityRotation *
                Quaternion.Inverse(initialConvertedRotation);

            receivedFirstOdom = true;

            Debug.Log(
                "[LIMO] Référence initiale capturée. " +
                "Unity restera à sa position de départ."
            );
        }

        // Déplacement depuis la première pose Gazebo.
        Vector3 deltaGazebo = gazeboPosition - initialGazeboPosition;

        // ROS : X avant, Y gauche, Z haut.
        // Unity : X droite, Y haut, Z avant.
        Vector3 deltaUnity = new Vector3(
            -deltaGazebo.y,
            deltaGazebo.z,
            deltaGazebo.x
        );

        targetUnityPosition =
            initialUnityPosition +
            frameAlignment * (deltaUnity * positionScale);

        float deltaYaw = gazeboYaw - initialGazeboYaw;

        // Éviter les sauts lors du passage de +pi à -pi.
        deltaYaw = Mathf.DeltaAngle(
            0f,
            deltaYaw * Mathf.Rad2Deg
        );

        if (invertYaw)
            deltaYaw = -deltaYaw;

        targetUnityRotation =
            initialUnityRotation *
            Quaternion.Euler(0f, -deltaYaw, 0f);

        hasPendingPose = true;
    }

    void FixedUpdate()
    {
        if (!receivedFirstOdom || !hasPendingPose || limoRoot == null)
            return;

        if (!smoothMotion)
        {
            limoRoot.SetPositionAndRotation(
                targetUnityPosition,
                targetUnityRotation
            );
        }
        else
        {
            float posAlpha =
                1f - Mathf.Exp(-positionLerpSpeed * Time.fixedDeltaTime);

            float rotAlpha =
                1f - Mathf.Exp(-rotationLerpSpeed * Time.fixedDeltaTime);

            limoRoot.position = Vector3.Lerp(
                limoRoot.position,
                targetUnityPosition,
                posAlpha
            );

            limoRoot.rotation = Quaternion.Slerp(
                limoRoot.rotation,
                targetUnityRotation,
                rotAlpha
            );
        }

        if (printPositions && Time.unscaledTime >= nextPrintTime)
        {
            nextPrintTime =
                Time.unscaledTime + Mathf.Max(0.1f, printInterval);

            Vector3 unityPosition = limoRoot.position;

            Debug.Log(
                $"[GAZEBO /odom] " +
                $"X={latestGazeboPosition.x:F3}, " +
                $"Y={latestGazeboPosition.y:F3}, " +
                $"Z={latestGazeboPosition.z:F3}, " +
                $"Yaw={latestGazeboYaw * Mathf.Rad2Deg:F1}° | " +
                $"[UNITY] " +
                $"X={unityPosition.x:F3}, " +
                $"Y={unityPosition.y:F3}, " +
                $"Z={unityPosition.z:F3}"
            );
        }
    }
}