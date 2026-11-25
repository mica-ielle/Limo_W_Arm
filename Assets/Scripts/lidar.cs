
using UnityEngine;
using Unity.Robotics.ROSTCPConnector;
using RosMessageTypes.Sensor;

public class LimoLidarVisualizer : MonoBehaviour
{
    [Header("ROS")]
    [SerializeField] private string scanTopic = "/scan";

    [Header("LiDAR Position")]
    [SerializeField] private Vector3 lidarOffset =
        new Vector3(0f, 0.20f, 0.20f);

    [SerializeField] private Vector3 lidarRotation =
        Vector3.zero;

    [Header("Visualization")]
    [SerializeField] private float pointSize = 0.035f;
    [SerializeField] private float minRange = 0.10f;
    [SerializeField] private float maxRange = 8.0f;
    [SerializeField] private int maxPoints = 5000;

    [SerializeField] private Color pointColor = Color.green;

    [Header("Orientation")]
    [SerializeField] private bool invertAngle = false;

    private ROSConnection ros;

    private ParticleSystem particleSystem;
    private ParticleSystem.Particle[] particles;

    private Transform particleTransform;
    private Material particleMaterial;

    private bool receivedFirstScan = false;

    private void Start()
    {
        CreateParticleSystem();

        ros = ROSConnection.GetOrCreateInstance();

        ros.Subscribe<LaserScanMsg>(
            scanTopic,
            ReceiveScan
        );

        Debug.Log(
            "[LIMO LIDAR] Abonné au topic " + scanTopic
        );
    }

    private void CreateParticleSystem()
    {
        GameObject lidarObject = new GameObject(
            "LIMO_LIDAR_POINTS"
        );

        particleTransform = lidarObject.transform;

        particleTransform.SetParent(transform, false);

        particleTransform.localPosition = lidarOffset;

        particleTransform.localRotation =
            Quaternion.Euler(lidarRotation);

        particleSystem =
            lidarObject.AddComponent<ParticleSystem>();

        var main = particleSystem.main;

        main.loop = true;
        main.playOnAwake = false;
        main.simulationSpace =
            ParticleSystemSimulationSpace.Local;

        main.maxParticles = maxPoints;
        main.startLifetime = 2f;
        main.startSpeed = 0f;
        main.startSize = pointSize;
        main.startColor = pointColor;

        var emission = particleSystem.emission;
        emission.enabled = false;

        var renderer =
            lidarObject.GetComponent<ParticleSystemRenderer>();

        renderer.renderMode =
            ParticleSystemRenderMode.Billboard;

        Shader shader = Shader.Find("Sprites/Default");

        if (shader != null)
        {
            particleMaterial = new Material(shader);
            renderer.material = particleMaterial;
        }

        particles =
            new ParticleSystem.Particle[maxPoints];

        particleSystem.Play();
    }

    private void ReceiveScan(LaserScanMsg scan)
    {

         Debug.Log(
            "[LIMO LIDAR] Mesures reçues : " +
            scan.ranges.Length
        );

        if (scan == null || scan.ranges == null)
            return;

        if (particles == null)
            return;

        int count = 0;

        int availablePoints = Mathf.Min(
            scan.ranges.Length,
            maxPoints
        );

        float minimum = Mathf.Max(
            minRange,
            scan.range_min
        );

        float maximum = Mathf.Min(
            maxRange,
            scan.range_max
        );

        for (int i = 0; i < availablePoints; i++)
        {
            float distance = scan.ranges[i];

            if (float.IsNaN(distance) ||
                float.IsInfinity(distance))
                continue;

            if (distance < minimum ||
                distance > maximum)
                continue;

            float angle =
                scan.angle_min +
                i * scan.angle_increment;

            if (invertAngle)
                angle = -angle;

            // ROS:
            // X = avant, Y = gauche
            //
            // Unity:
            // X = droite, Z = avant

            float x = -Mathf.Sin(angle) * distance;
            float z = Mathf.Cos(angle) * distance;

            particles[count] = new ParticleSystem.Particle
            {
                position = new Vector3(x, 0f, z),
                startColor = pointColor,
                startSize = pointSize,
                startLifetime = 2f,
                remainingLifetime = 2f
            };

            count++;
        }

        particleSystem.SetParticles(
            particles,
            count
        );

        if (!receivedFirstScan)
        {
            receivedFirstScan = true;

            Debug.Log(
                "[LIMO LIDAR] Premier scan reçu ! Points : "
                + count
            );
        }
    }

    private void OnDestroy()
    {
        if (particleSystem != null)
            particleSystem.Stop();

        if (particleMaterial != null)
            Destroy(particleMaterial);
    }
}
