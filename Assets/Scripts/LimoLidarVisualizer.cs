using UnityEngine;
using Unity.Robotics.ROSTCPConnector;
using RosMessageTypes.Sensor;

public class LimoLidarVisualizer : MonoBehaviour
{
    [Header("ROS")]
    [SerializeField] private string scanTopic = "/scan";
    [SerializeField, Min(0.1f)] private float scanTimeout = 2f;

    [Header("Montage du LiDAR")]
    [SerializeField] private Vector3 lidarOffset = new Vector3(0f, 0.20f, 0.20f);
    [SerializeField] private Vector3 lidarRotation;
    [SerializeField] private bool invertAngle;
    [SerializeField, Min(0.0001f)] private float distanceScale = 1f;

    [Header("Affichage")]
    [SerializeField] private Material pointMaterial;
    [SerializeField, Min(0.001f)] private float pointSize = 0.035f;
    [SerializeField, Min(0f)] private float minRange = 0.10f;
    [SerializeField, Min(0.001f)] private float maxRange = 8f;
    [SerializeField, Min(1)] private int maxPoints = 5000;
    [SerializeField] private Color pointColor = Color.green;

    private ParticleSystem pointSystem;
    private ParticleSystem.Particle[] particles;
    private Material runtimeMaterial;
    private LaserScanMsg pendingScan;
    private float lastScanTime;
    private bool waitingWarning;

    private void Start()
    {
        if (string.IsNullOrWhiteSpace(scanTopic) || !CreatePointSystem())
        {
            Debug.LogError("[LIMO LIDAR] Vérifier le topic, le matériau et l'échelle du capteur.", this);
            enabled = false;
            return;
        }

        lastScanTime = Time.unscaledTime;
        ROSConnection.GetOrCreateInstance().Subscribe<LaserScanMsg>(scanTopic, ReceiveScan);
    }

    private bool CreatePointSystem()
    {
        var mountScale = transform.lossyScale;
        if (Mathf.Abs(mountScale.x) < 0.0001f || Mathf.Abs(mountScale.y) < 0.0001f ||
            Mathf.Abs(mountScale.z) < 0.0001f)
            return false;

        if (pointMaterial == null)
        {
            Shader shader = Shader.Find("Universal Render Pipeline/Particles/Unlit") ??
                            Shader.Find("Particles/Standard Unlit");
            if (shader == null)
                return false;
            runtimeMaterial = new Material(shader);
        }

        var points = new GameObject("LIMO_LIDAR_POINTS");
        Transform mount = points.transform;
        mount.SetParent(transform, false);
        mount.localPosition = lidarOffset;
        mount.localRotation = Quaternion.Euler(lidarRotation);
        // Les mesures sont en mètres, même lorsque le modèle est agrandi dans la scène.
        Vector3 scale = mount.lossyScale;
        mount.localScale = new Vector3(1f / scale.x, 1f / scale.y, 1f / scale.z);

        pointSystem = points.AddComponent<ParticleSystem>();
        var main = pointSystem.main;
        main.playOnAwake = false;
        main.loop = true;
        main.simulationSpace = ParticleSystemSimulationSpace.Local;
        main.maxParticles = Mathf.Max(1, maxPoints);
        main.startSpeed = 0f;
        main.gravityModifier = 0f;
        main.useUnscaledTime = true;
        var emission = pointSystem.emission;
        emission.enabled = false;

        var renderer = points.GetComponent<ParticleSystemRenderer>();
        renderer.renderMode = ParticleSystemRenderMode.Billboard;
        renderer.sharedMaterial = pointMaterial != null ? pointMaterial : runtimeMaterial;
        renderer.maxParticleSize = 0.5f;

        particles = new ParticleSystem.Particle[main.maxParticles];
        pointSystem.Play();
        return true;
    }

    private void ReceiveScan(LaserScanMsg scan)
    {
        if (isActiveAndEnabled)
            pendingScan = scan;
    }

    private void LateUpdate()
    {
        if (pendingScan != null)
        {
            LaserScanMsg scan = pendingScan;
            pendingScan = null;
            if (DrawScan(scan))
            {
                lastScanTime = Time.unscaledTime;
                waitingWarning = false;
            }
        }

        if (Time.unscaledTime - lastScanTime >= scanTimeout && !waitingWarning)
        {
            pointSystem.Clear();
            Debug.LogWarning($"[LIMO LIDAR] Aucun scan exploitable sur {scanTopic}.", this);
            waitingWarning = true;
        }
    }

    private bool DrawScan(LaserScanMsg scan)
    {
        if (scan.ranges == null || scan.ranges.Length == 0 ||
            !float.IsFinite(scan.angle_min) || !float.IsFinite(scan.angle_increment) ||
            scan.angle_increment == 0f && scan.ranges.Length > 1 ||
            !float.IsFinite(scan.range_min) || float.IsNaN(scan.range_max))
            return false;

        float minimum = Mathf.Max(minRange, scan.range_min);
        float maximum = Mathf.Min(maxRange, scan.range_max);
        if (maximum < minimum)
            return false;

        int beams = scan.ranges.Length;
        int samples = Mathf.Min(beams, particles.Length);
        int count = 0;
        for (int i = 0; i < samples; i++)
        {
            // Si le tampon est plus petit que le scan, échantillonner sur tout l'arc.
            int beam = samples == 1 ? 0 : (int)((long)i * (beams - 1) / (samples - 1));
            float distance = scan.ranges[beam];
            if (!float.IsFinite(distance) || distance < minimum || distance > maximum)
                continue;

            float angle = scan.angle_min + beam * scan.angle_increment;
            if (!float.IsFinite(angle))
                continue;
            if (invertAngle)
                angle = -angle;

            particles[count++] = new ParticleSystem.Particle
            {
                position = ToUnityPoint(distance * distanceScale, angle),
                startColor = pointColor,
                startSize = pointSize,
                startLifetime = scanTimeout,
                remainingLifetime = scanTimeout
            };
        }

        if (count > 0)
            pointSystem.SetParticles(particles, count);
        else
            pointSystem.Clear();

        return true;
    }

    internal static Vector3 ToUnityPoint(float distance, float angle)
    {
        // ROS : angle zéro en avant, angles positifs vers la gauche.
        return new Vector3(-(float)System.Math.Sin(angle) * distance, 0f,
            (float)System.Math.Cos(angle) * distance);
    }

    private void OnDisable()
    {
        pendingScan = null;
        if (pointSystem != null)
            pointSystem.Clear();
    }

    private void OnDestroy()
    {
        if (pointSystem != null)
            Destroy(pointSystem.gameObject);
        if (runtimeMaterial != null)
            Destroy(runtimeMaterial);
    }
}
