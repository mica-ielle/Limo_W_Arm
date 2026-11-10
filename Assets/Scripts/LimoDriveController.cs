
using System.Collections.Generic;
using System.Text;
using UnityEngine;

#if ENABLE_INPUT_SYSTEM
using UnityEngine.InputSystem;
using UnityEngine.InputSystem.Controls;
#endif

#if UNITY_6000_0_OR_NEWER
using PhysMat = UnityEngine.PhysicsMaterial;
using PhysCombine = UnityEngine.PhysicsMaterialCombine;
#else
using PhysMat = UnityEngine.PhysicMaterial;
using PhysCombine = UnityEngine.PhysicMaterialCombine;
#endif

// À placer sur la racine du LIMO.
// Z/S : avancer/reculer
// Q/D : tourner
public class LimoDriveController : MonoBehaviour
{
    [Header("ISOLATION DES ARTICULATIONS")]

    [Tooltip("Racine de la partie mécanique du LIMO. Vide = cet objet.")]
    public Transform limoMechanismRoot;

    [Tooltip("Racine du MyCobot à exclure complètement du contrôleur LIMO.")]
    public Transform excludeFromLimoControl;

    [Tooltip("Racine ArticulationBody du LIMO. À assigner si possible.")]
    public ArticulationBody limoRootBody;

    [Header("GÉOMÉTRIE")]
    public bool autoWheelRadius = true;
    public float wheelRadius = 0.045f;
    public float trackWidth = 0.172f;

    [Header("VITESSES / BRAQUAGE")]
    public float maxLinearSpeed = 0.5f;
    public float maxAngularSpeed = 1.5f;
    public float maxSteerAngleDeg = 20f;

    [Tooltip("Vitesse de changement de l'angle de braquage en degrés/seconde.")]
    public float steerRateDegPerSec = 60f;

    [Header("MOTEURS DES ROUES")]
    public float driveDamping = 200f;
    public float driveForceLimit = 500f;

    [Header("MOTEURS DE DIRECTION")]
    public float steerStiffness = 8000f;
    public float steerDamping = 400f;
    public float steerForceLimit = 500f;

    [Header("ADHÉRENCE")]
    public bool applyWheelFriction = true;
    public float wheelFriction = 1.5f;
    public Collider ground;

    [Header("SKID-STEER")]
    public bool turnAssist = true;
    [Range(1f, 30f)]
    public float turnAssistStrength = 12f;
    public bool invertTurnAssist = false;

    [Header("CORRECTIONS DE SENS")]
    public bool flipForward;
    public bool invertLeft;
    public bool invertRight;
    public bool invertSteer;

    [Header("COMMANDES")]
    public bool useKeyboard = true;
    public float cmdLinear;
    public float cmdAngular;

    [Header("DEBUG")]
    public bool showDebugOverlay = true;
    public bool autoTestForward = false;
    public bool autoTestTurn = false;

    private class DriveWheel
    {
        public ArticulationBody body;
        public bool left;
        public float sign;
        public float target;
        public float height = float.NaN;
        public Collider[] cols;
    }

    private class SteerHinge
    {
        public ArticulationBody body;
        public bool left;
        public float sign;
        public float target;
        public float currentTarget;
    }

    private readonly List<DriveWheel> driveWheels = new List<DriveWheel>();
    private readonly List<SteerHinge> steerHinges = new List<SteerHinge>();
    private readonly List<Collider> chassisCols = new List<Collider>();

    private ArticulationBody rootBody;
    private bool ackermannMode;

    private Vector3 lastPos;
    private Vector3 lastFwd;

    private float curV;
    private float curW;
    private float fwdSpeed;
    private float yawRate;
    private float chassisClear = float.NaN;

    private Transform SearchRoot =>
        limoMechanismRoot != null ? limoMechanismRoot : transform;

    private bool IsExcluded(Transform candidate)
    {
        if (candidate == null || excludeFromLimoControl == null)
            return false;

        return candidate == excludeFromLimoControl ||
               candidate.IsChildOf(excludeFromLimoControl);
    }

    private ArticulationBody[] GetLimoBodies()
    {
        ArticulationBody[] all =
            SearchRoot.GetComponentsInChildren<ArticulationBody>(true);

        List<ArticulationBody> result =
            new List<ArticulationBody>();

        foreach (ArticulationBody body in all)
        {
            if (body == null || IsExcluded(body.transform))
                continue;

            result.Add(body);
        }

        return result.ToArray();
    }

    private Collider[] GetLimoColliders()
    {
        Collider[] all =
            SearchRoot.GetComponentsInChildren<Collider>(true);

        List<Collider> result = new List<Collider>();

        foreach (Collider col in all)
        {
            if (col == null || IsExcluded(col.transform))
                continue;

            result.Add(col);
        }

        return result.ToArray();
    }

    private void Start()
    {
        InitializeLimo();
    }

    private void InitializeLimo()
    {

        driveWheels.Clear();
        steerHinges.Clear();
        chassisCols.Clear();

        // IMPORTANT :
        // Ne désactive plus les scripts Controller/FKRobot des enfants.
        // Le contrôleur du MyCobot doit rester actif.

        ArticulationBody[] bodies = GetLimoBodies();

        if (limoRootBody == null)
        {
            foreach (ArticulationBody body in bodies)
            {
                if (body.isRoot)
                {
                    limoRootBody = body;
                    break;
                }
            }
        }

        rootBody = limoRootBody;

        if (rootBody == null)
        {
            Debug.LogError(
                "[LIMO] Racine ArticulationBody introuvable. " +
                "Assigne limoRootBody dans l'Inspector."
            );
        }
        else
        {
            if (rootBody.immovable)
                rootBody.immovable = false;

            lastPos = rootBody.transform.position;
            lastFwd = rootBody.transform.forward;
        }

        foreach (ArticulationBody ab in bodies)
        {

            if (ab == null)
                continue;

            // On ne modifie plus les paramètres physiques
            // de toutes les articulations du robot.
            ab.maxAngularVelocity = 100f;

            if (ab.jointType != ArticulationJointType.RevoluteJoint)
                continue;

            string n = ab.name.ToLowerInvariant();

            bool isSteer =
                n.Contains("steer") ||
                n.Contains("hinge") ||
                n.Contains("direction");

            bool isWheel = n.Contains("wheel");

            Vector3 axis =
                ab.transform.rotation *
                ab.anchorRotation *
                Vector3.right;

            float dotUp = Vector3.Dot(axis, transform.up);
            float dotRight = Vector3.Dot(axis, transform.right);

            if (isSteer && isWheel)
                isWheel = Mathf.Abs(dotUp) <= Mathf.Abs(dotRight);

            if (!isSteer && !isWheel && Mathf.Abs(dotUp) > 0.7f)
                isSteer = true;

            bool left = GetLeftSide(ab.transform, n);

            if (isSteer)
            {
                ArticulationDrive d = ab.xDrive;

                d.stiffness = steerStiffness;
                d.damping = steerDamping;
                d.forceLimit = steerForceLimit;

                float initialAngle =
                    ab.jointPosition.dofCount > 0
                    ? ab.jointPosition[0] * Mathf.Rad2Deg
                    : 0f;

                d.target = initialAngle;
                ab.xDrive = d;

                steerHinges.Add(new SteerHinge
                {
                    body = ab,
                    left = left,
                    sign = Mathf.Abs(dotUp) > 0.1f
                        ? Mathf.Sign(dotUp)
                        : 1f,
                    target = initialAngle,
                    currentTarget = initialAngle
                });

                Debug.Log(
                    $"[LIMO] Direction : {ab.name} " +
                    $"({(left ? "gauche" : "droite")})"
                );
            }
            else if (isWheel)
            {
                if (Mathf.Abs(dotRight) < 0.5f)
                {
                    Debug.LogWarning(
                        $"[LIMO] Axe inattendu pour {ab.name}. " +
                        "Vérifie l'axe de l'articulation URDF."
                    );
                }

                ab.twistLock = ArticulationDofLock.FreeMotion;

                ArticulationDrive d = ab.xDrive;
                d.stiffness = 0f;
                d.damping = driveDamping;
                d.forceLimit = driveForceLimit;
                d.targetVelocity = 0f;
                ab.xDrive = d;

                driveWheels.Add(new DriveWheel
                {
                    body = ab,
                    cols = ab.GetComponentsInChildren<Collider>(),
                    left = left,
                    sign = Mathf.Abs(dotRight) > 0.1f
                        ? Mathf.Sign(dotRight)
                        : 1f
                });

                Debug.Log(
                    $"[LIMO] Roue : {ab.name} " +
                    $"({(left ? "gauche" : "droite")})"
                );
            }
        }

        ackermannMode = steerHinges.Count > 0;

        Debug.Log(
            ackermannMode
            ? $"[LIMO] ACKERMANN : {steerHinges.Count} direction(s), " +
              $"{driveWheels.Count} roue(s)."
            : $"[LIMO] SKID-STEER : {driveWheels.Count} roue(s)."
        );

        if (driveWheels.Count == 0)
        {
            Debug.LogError(
                "[LIMO] Aucune roue motrice détectée. " +
                "Vérifie les noms des articulations."
            );
        }

        if (!ackermannMode)
        {
            int leftCount = 0;
            int rightCount = 0;

            foreach (DriveWheel w in driveWheels)
            {
                if (w.left) leftCount++;
                else rightCount++;
            }

            if (leftCount == 0 || rightCount == 0)
            {
                Debug.LogError(
                    "[LIMO] Mauvaise classification gauche/droite."
                );
            }
        }

        foreach (Collider c in GetLimoColliders())
        {
            ArticulationBody attached = c.attachedArticulationBody;

            bool belongsToWheel = false;

            foreach (DriveWheel wheel in driveWheels)
            {
                if (attached == wheel.body)
                {
                    belongsToWheel = true;
                    break;
                }
            }

            foreach (SteerHinge hinge in steerHinges)
            {
                if (attached == hinge.body)
                {
                    belongsToWheel = true;
                    break;
                }
            }

            if (!belongsToWheel)
                chassisCols.Add(c);
        }

        if (autoWheelRadius)
            MeasureWheelRadius();

        if (applyWheelFriction)
            ConfigureWheelFriction();

        Debug.Log(
            "[LIMO] Initialisation terminée. " +
            "Les articulations du MyCobot sont exclues."
        );
    }

    private bool GetLeftSide(Transform joint, string name)
    {
        if (name.Contains("left"))
            return true;

        if (name.Contains("right"))
            return false;

        return SearchRoot.InverseTransformPoint(joint.position).x < 0f;
    }

    private void MeasureWheelRadius()
    {
        float sum = 0f;
        int count = 0;

        foreach (DriveWheel wheel in driveWheels)
        {
            if (wheel.cols == null || wheel.cols.Length == 0)
                continue;

            Bounds bounds = wheel.cols[0].bounds;

            for (int i = 1; i < wheel.cols.Length; i++)
                bounds.Encapsulate(wheel.cols[i].bounds);

            float radius = bounds.extents.y;

            if (radius > 0.01f && radius < 0.5f)
            {
                sum += radius;
                count++;
            }
        }

        if (count > 0)
        {
            wheelRadius = sum / count;

            Debug.Log(
                $"[LIMO] Rayon mesuré : {wheelRadius:F4} m"
            );
        }
    }

    private void ConfigureWheelFriction()
    {
        PhysMat mat = new PhysMat("LimoWheel")
        {
            staticFriction = wheelFriction,
            dynamicFriction = wheelFriction,
            frictionCombine = PhysCombine.Maximum
        };

        foreach (DriveWheel wheel in driveWheels)
        {
            foreach (Collider col in wheel.cols)
            {
                if (col != null)
                    col.sharedMaterial = mat;
            }
        }

        if (ground != null)
            ground.sharedMaterial = mat;
    }

    private void FixedUpdate()
    {
        float v;
        float w;

        if (autoTestTurn)
        {
            v = 0f;
            w = 1f;
        }
        else if (autoTestForward)
        {
            v = 0.3f;
            w = 0f;
        }
        else if (useKeyboard)
        {
            ReadKeyboard(out v, out w);

            float rawW = w;

            v *= maxLinearSpeed;
            w = ackermannMode
                ? rawW
                : rawW * maxAngularSpeed;
        }
        else
        {
            v = cmdLinear;
            w = cmdAngular;
        }

        curV = v;
        curW = w;

        if (rootBody != null &&
            (Mathf.Abs(v) > 0.001f || Mathf.Abs(w) > 0.001f))
        {
            rootBody.WakeUp();
        }

        float forwardSign = flipForward ? -1f : 1f;

        if (ackermannMode)
        {
            float steerSign = invertSteer ? -1f : 1f;

            foreach (SteerHinge hinge in steerHinges)
            {
                hinge.target =
                    hinge.sign *
                    steerSign *
                    w *
                    maxSteerAngleDeg;

                hinge.currentTarget = Mathf.MoveTowards(
                    hinge.currentTarget,
                    hinge.target,
                    steerRateDegPerSec * Time.fixedDeltaTime
                );

                ArticulationDrive d = hinge.body.xDrive;
                d.target = hinge.currentTarget;
                hinge.body.xDrive = d;
            }

            foreach (DriveWheel wheel in driveWheels)
            {
                float direction = wheel.left
                    ? (invertLeft ? -1f : 1f)
                    : (invertRight ? -1f : 1f);

                wheel.target =
                    wheel.sign *
                    direction *
                    forwardSign *
                    v / Mathf.Max(wheelRadius, 0.001f) *
                    Mathf.Rad2Deg;

                ArticulationDrive d = wheel.body.xDrive;
                d.targetVelocity = wheel.target;
                wheel.body.xDrive = d;
            }
        }
        else
        {
            float vLeft = v - w * trackWidth * 0.5f;
            float vRight = v + w * trackWidth * 0.5f;

            foreach (DriveWheel wheel in driveWheels)
            {
                float wheelSpeed = wheel.left ? vLeft : vRight;

                float direction = wheel.left
                    ? (invertLeft ? -1f : 1f)
                    : (invertRight ? -1f : 1f);

                wheel.target =
                    wheel.sign *
                    direction *
                    forwardSign *
                    wheelSpeed / Mathf.Max(wheelRadius, 0.001f) *
                    Mathf.Rad2Deg;

                ArticulationDrive d = wheel.body.xDrive;
                d.targetVelocity = wheel.target;
                wheel.body.xDrive = d;
            }

            if (turnAssist && rootBody != null)
            {
                float direction = invertTurnAssist ? -1f : 1f;

                Vector3 av = rootBody.angularVelocity;

                av.y = Mathf.Lerp(
                    av.y,
                    direction * w,
                    Time.fixedDeltaTime * turnAssistStrength
                );

                rootBody.angularVelocity = av;
            }
        }

        UpdateDiagnostics();
    }

    private void UpdateDiagnostics()
    {
        if (rootBody == null)
            return;

        Vector3 p = rootBody.transform.position;
        Vector3 fwd = rootBody.transform.forward;

        float dt = Time.fixedDeltaTime;

        float instV = Vector3.Dot(p - lastPos, fwd) / dt;

        float instW =
            -Vector3.SignedAngle(lastFwd, fwd, Vector3.up) / dt;

        fwdSpeed = Mathf.Lerp(fwdSpeed, instV, 0.2f);
        yawRate = Mathf.Lerp(yawRate, instW, 0.2f);

        lastPos = p;
        lastFwd = fwd;

        foreach (DriveWheel wheel in driveWheels)
        {
            if (wheel.cols == null || wheel.cols.Length == 0)
                continue;

            Bounds b = wheel.cols[0].bounds;

            for (int i = 1; i < wheel.cols.Length; i++)
                b.Encapsulate(wheel.cols[i].bounds);

            float gy = GroundY(b.center);

            wheel.height = float.IsNaN(gy)
                ? float.NaN
                : b.center.y - gy;
        }

        float minY = float.MaxValue;

        foreach (Collider c in chassisCols)
        {
            if (c != null && c.enabled)
                minY = Mathf.Min(minY, c.bounds.min.y);
        }

        float groundY = GroundY(transform.position + Vector3.up);

        chassisClear =
            float.IsNaN(groundY) || minY == float.MaxValue
            ? float.NaN
            : minY - groundY;
    }

    private float GroundY(Vector3 origin)
    {
        RaycastHit[] hits = Physics.RaycastAll(
            origin,
            Vector3.down,
            5f,
            ~0,
            QueryTriggerInteraction.Ignore
        );

        float best = float.NaN;
        float bestDistance = float.MaxValue;

        foreach (RaycastHit hit in hits)
        {
            if (hit.collider.transform.IsChildOf(SearchRoot))
                continue;

            if (hit.distance < bestDistance)
            {
                bestDistance = hit.distance;
                best = hit.point.y;
            }
        }

        return best;
    }

    private void ReadKeyboard(out float v, out float w)
    {
        v = 0f;
        w = 0f;

#if ENABLE_INPUT_SYSTEM
        Keyboard k = Keyboard.current;

        if (k == null)
            return;

        if (Pressed(k, "z", k.wKey) || k.upArrowKey.isPressed)
            v += 1f;

        if (Pressed(k, "s", k.sKey) || k.downArrowKey.isPressed)
            v -= 1f;

        if (Pressed(k, "q", k.aKey) || k.leftArrowKey.isPressed)
            w -= 1f;

        if (Pressed(k, "d", k.dKey) || k.rightArrowKey.isPressed)
            w += 1f;
#else
        if (Input.GetKey(KeyCode.Z) || Input.GetKey(KeyCode.UpArrow))
            v += 1f;

        if (Input.GetKey(KeyCode.S) || Input.GetKey(KeyCode.DownArrow))
            v -= 1f;

        if (Input.GetKey(KeyCode.Q) || Input.GetKey(KeyCode.LeftArrow))
            w -= 1f;

        if (Input.GetKey(KeyCode.D) || Input.GetKey(KeyCode.RightArrow))
            w += 1f;
#endif
    }

#if ENABLE_INPUT_SYSTEM
    private static bool Pressed(
        Keyboard keyboard,
        string letter,
        KeyControl fallback)
    {
        KeyControl key =
            keyboard.FindKeyOnCurrentKeyboardLayout(letter);

        return (key ?? fallback).isPressed;
    }
#endif

    private void OnGUI()
    {
        if (!showDebugOverlay)
            return;

        StringBuilder sb = new StringBuilder();

        sb.AppendLine(
            $"Mode : {(ackermannMode ? "ACKERMANN" : "SKID-STEER")}"
        );

        sb.AppendLine(
            $"Commande : v={curV:F2} m/s | w={curW:F2}"
        );

        sb.AppendLine(
            $"Mesure : avance {fwdSpeed:F2} m/s | rotation {yawRate:F1} °/s"
        );

        sb.AppendLine(
            $"Garde au sol : " +
            (float.IsNaN(chassisClear) ? "?" : chassisClear.ToString("F3") + " m")
        );

        foreach (SteerHinge hinge in steerHinges)
        {
            float real = hinge.body.jointPosition.dofCount > 0
                ? hinge.body.jointPosition[0] * Mathf.Rad2Deg
                : 0f;

            sb.AppendLine(
                $"{hinge.body.name} cible {hinge.target:F1}° | réel {real:F1}°"
            );
        }

        foreach (DriveWheel wheel in driveWheels)
        {
            float real = wheel.body.jointVelocity.dofCount > 0
                ? wheel.body.jointVelocity[0] * Mathf.Rad2Deg
                : 0f;

            sb.AppendLine(
                $"{wheel.body.name} cible {wheel.target:F1} | réel {real:F1} °/s"
            );
        }

        if (!float.IsNaN(chassisClear) && chassisClear < 0.003f)
            sb.AppendLine("ATTENTION : le châssis touche le sol.");

        if (ackermannMode &&
            Mathf.Abs(curW) > 0.05f &&
            Mathf.Abs(curV) < 0.05f)
        {
            sb.AppendLine(
                "NOTE : en Ackermann, avance pour effectuer le virage."
            );
        }

        int lines = sb.ToString().Split('\n').Length;

        GUI.Box(
            new Rect(10, 10, 680, 20 + 18 * lines),
            "LIMO DEBUG"
        );

        GUI.Label(
            new Rect(20, 30, 660, 18 * lines),
            sb.ToString()
        );
    }
}
