
using System.Collections.Generic;
using UnityEngine;

#if ENABLE_INPUT_SYSTEM
using UnityEngine.InputSystem;
#endif

namespace Unity.Robotics.UrdfImporter.Control
{
    public class MyCobot280Controller : MonoBehaviour
    {
        [Header("ISOLATION DU BRAS")]

        [Tooltip("Racine du MyCobot uniquement. Ne pas assigner la racine du LIMO.")]
        public Transform armRoot;

        [Tooltip("Assigner manuellement J1, J2, J3, J4, J5, J6 dans cet ordre.")]
        public ArticulationBody[] armJointAssignments =
            new ArticulationBody[6];

        [Header("MOTEURS DU BRAS")]
        public float speed = 20f;
        public float forceLimit = 100f;
        public float stiffness = 10000f;
        public float damping = 100f;

        [Header("PINCE")]
        public float gripperSpeed = 15f;

        [Tooltip("Articulations du doigt gauche")]
        public ArticulationBody[] leftFingerJoints;

        [Tooltip("Articulations du doigt droit")]
        public ArticulationBody[] rightFingerJoints;

        public float leftDirectionSign = -1f;
        public float rightDirectionSign = 1f;

        [Header("CONFIGURATION")]
        [Tooltip("Configure les moteurs des six articulations.")]
        public bool configureJointDrives = true;

        [Header("VISUALISATION")]
        public Color highLightColor = Color.red;

        private readonly List<ArticulationBody> armJoints =
            new List<ArticulationBody>();

        private readonly Dictionary<Renderer, Color> originalColors =
            new Dictionary<Renderer, Color>();

        private ArticulationBody selectedJoint;
        private int selectedIndex = -1;

        private readonly KeyCode[] jointKeys =
        {
            KeyCode.M,
            KeyCode.L,
            KeyCode.K,
            KeyCode.J,
            KeyCode.H,
            KeyCode.G
        };

        private void Start()
        {
            InitializeRobot();
        }

        private void InitializeRobot()
        {
            armJoints.Clear();

            Transform searchRoot =
                armRoot != null ? armRoot : transform;

            // OPTION 1 : articulations assignées manuellement.
            bool hasManualAssignments =
                armJointAssignments != null &&
                armJointAssignments.Length > 0;

            if (hasManualAssignments)
            {
                if (armJointAssignments.Length < 6)
                {
                    Debug.LogError(
                        "[MYCOBOT] Il faut assigner les six articulations J1 à J6."
                    );

                    return;
                }

                for (int i = 0; i < 6; i++)
                {
                    ArticulationBody joint = armJointAssignments[i];

                    if (joint == null)
                    {
                        Debug.LogError(
                            $"[MYCOBOT] J{i + 1} n'est pas assignée dans l'Inspector."
                        );

                        armJoints.Clear();
                        return;
                    }

                    if (!joint.transform.IsChildOf(searchRoot) &&
                        joint.transform != searchRoot)
                    {
                        Debug.LogError(
                            $"[MYCOBOT] {joint.name} n'appartient pas à armRoot."
                        );

                        armJoints.Clear();
                        return;
                    }

                    if (joint.jointType != ArticulationJointType.RevoluteJoint)
                    {
                        Debug.LogError(
                            $"[MYCOBOT] {joint.name} n'est pas une articulation Revolute."
                        );

                        armJoints.Clear();
                        return;
                    }

                    armJoints.Add(joint);
                }
            }
            else
            {
                // OPTION 2 : détection automatique si aucune articulation
                // n'a été assignée.
                ArticulationBody[] bodies =
                    searchRoot.GetComponentsInChildren<ArticulationBody>(true);

                foreach (ArticulationBody body in bodies)
                {
                    if (body == null)
                        continue;

                    if (body.jointType != ArticulationJointType.RevoluteJoint)
                        continue;

                    if (IsFingerJoint(body))
                        continue;

                    armJoints.Add(body);
                }

                if (armJoints.Count != 6)
                {
                    Debug.LogError(
                        "[MYCOBOT] La détection automatique a trouvé " +
                        armJoints.Count +
                        " articulations. Assigne J1 à J6 manuellement."
                    );

                    return;
                }

                Debug.LogWarning(
                    "[MYCOBOT] Détection automatique utilisée. " +
                    "Pour garantir l'ordre J1-J6, assigne les articulations manuellement."
                );
            }

            // Configuration des six articulations seulement.
            for (int i = 0; i < armJoints.Count; i++)
            {
                ArticulationBody joint = armJoints[i];

                if (joint == null)
                    continue;

                if (configureJointDrives)
                {
                    ArticulationDrive drive = joint.xDrive;

                    drive.stiffness = stiffness;
                    drive.damping = damping;
                    drive.forceLimit = forceLimit;

                    // Conserver la position actuelle au démarrage.
                    if (joint.jointPosition.dofCount > 0)
                    {
                        drive.target =
                            joint.jointPosition[0] * Mathf.Rad2Deg;
                    }

                    joint.xDrive = drive;
                }

                Debug.Log(
                    $"[MYCOBOT] J{i + 1} assignée : {joint.name}"
                );
            }

            Debug.Log(
                "[MYCOBOT] Bras initialisé : " +
                armJoints.Count + " articulations."
            );

            ValidateGripper();

            SelectJoint(0);
        }

        private bool IsFingerJoint(ArticulationBody body)
        {
            return ContainsJoint(leftFingerJoints, body) ||
                   ContainsJoint(rightFingerJoints, body);
        }

        private bool ContainsJoint(
            ArticulationBody[] joints,
            ArticulationBody body)
        {
            if (joints == null)
                return false;

            foreach (ArticulationBody joint in joints)
            {
                if (joint == body)
                    return true;
            }

            return false;
        }

        private int CountValidJoints(ArticulationBody[] joints)
        {
            if (joints == null)
                return 0;

            int count = 0;

            foreach (ArticulationBody joint in joints)
            {
                if (joint != null)
                    count++;
            }

            return count;
        }

        private void ValidateGripper()
        {
            if (CountValidJoints(leftFingerJoints) == 0)
            {
                Debug.LogWarning(
                    "[MYCOBOT] Aucune articulation assignée au doigt gauche."
                );
            }

            if (CountValidJoints(rightFingerJoints) == 0)
            {
                Debug.LogWarning(
                    "[MYCOBOT] Aucune articulation assignée au doigt droit."
                );
            }
        }

        private void Update()
        {
            if (armJoints.Count == 6)
                HandleArmInput();

            HandleGripperInput();
        }

        // ==========================================
        // COMMANDES DU BRAS
        // ==========================================

        private void HandleArmInput()
        {
            for (int i = 0; i < 6; i++)
            {
                KeyCode key = jointKeys[i];

                if (GetKeyDown(key))
                    SelectJoint(i);

                if (GetKey(key))
                {
                    float direction = GetKey(KeyCode.LeftShift) ||
                                      GetKey(KeyCode.RightShift)
                        ? -1f
                        : 1f;

                    MoveJoint(i, direction);
                }
            }
        }

        private void MoveJoint(int index, float direction)
        {
            if (index < 0 || index >= armJoints.Count)
                return;

            ArticulationBody joint = armJoints[index];

            if (joint == null)
                return;

            ArticulationDrive drive = joint.xDrive;

            float newTarget =
                drive.target +
                direction * speed * Time.deltaTime;

            drive.target = Mathf.Clamp(
                newTarget,
                drive.lowerLimit,
                drive.upperLimit
            );

            joint.xDrive = drive;
        }

        // ==========================================
        // COMMANDE DE LA PINCE
        // ==========================================

        private void HandleGripperInput()
        {
            if (GetKey(KeyCode.O))
            {
                MoveFingerGroup(
                    leftFingerJoints,
                    leftDirectionSign
                );

                MoveFingerGroup(
                    rightFingerJoints,
                    rightDirectionSign
                );
            }

            if (GetKey(KeyCode.P))
            {
                MoveFingerGroup(
                    leftFingerJoints,
                    -leftDirectionSign
                );

                MoveFingerGroup(
                    rightFingerJoints,
                    -rightDirectionSign
                );
            }
        }

        private void MoveFingerGroup(
            ArticulationBody[] joints,
            float direction)
        {
            if (joints == null)
                return;

            foreach (ArticulationBody joint in joints)
            {
                if (joint == null)
                    continue;

                ArticulationDrive drive = joint.xDrive;

                float newTarget =
                    drive.target +
                    direction * gripperSpeed * Time.deltaTime;

                drive.target = Mathf.Clamp(
                    newTarget,
                    drive.lowerLimit,
                    drive.upperLimit
                );

                joint.xDrive = drive;
            }
        }

        // ==========================================
        // GESTION DES TOUCHES
        // ==========================================

        private bool GetKey(KeyCode key)
        {
#if ENABLE_INPUT_SYSTEM
            Keyboard keyboard = Keyboard.current;

            if (keyboard == null)
                return false;

            switch (key)
            {
                case KeyCode.M: return keyboard.mKey.isPressed;
                case KeyCode.L: return keyboard.lKey.isPressed;
                case KeyCode.K: return keyboard.kKey.isPressed;
                case KeyCode.J: return keyboard.jKey.isPressed;
                case KeyCode.H: return keyboard.hKey.isPressed;
                case KeyCode.G: return keyboard.gKey.isPressed;
                case KeyCode.O: return keyboard.oKey.isPressed;
                case KeyCode.P: return keyboard.pKey.isPressed;
                case KeyCode.LeftShift: return keyboard.leftShiftKey.isPressed;
                case KeyCode.RightShift: return keyboard.rightShiftKey.isPressed;
                default: return false;
            }
#else
            return Input.GetKey(key);
#endif
        }

        private bool GetKeyDown(KeyCode key)
        {
#if ENABLE_INPUT_SYSTEM
            Keyboard keyboard = Keyboard.current;

            if (keyboard == null)
                return false;

            switch (key)
            {
                case KeyCode.M: return keyboard.mKey.wasPressedThisFrame;
                case KeyCode.L: return keyboard.lKey.wasPressedThisFrame;
                case KeyCode.K: return keyboard.kKey.wasPressedThisFrame;
                case KeyCode.J: return keyboard.jKey.wasPressedThisFrame;
                case KeyCode.H: return keyboard.hKey.wasPressedThisFrame;
                case KeyCode.G: return keyboard.gKey.wasPressedThisFrame;
                default: return false;
            }
#else
            return Input.GetKeyDown(key);
#endif
        }

        // ==========================================
        // SÉLECTION DES ARTICULATIONS
        // ==========================================

        private void SelectJoint(int index)
        {
            if (index < 0 || index >= armJoints.Count)
                return;

            RestoreColors();

            selectedIndex = index;
            selectedJoint = armJoints[index];

            HighlightJoint(selectedJoint);

            Debug.Log(
                $"[MYCOBOT] J{index + 1} sélectionnée : " +
                selectedJoint.name
            );
        }

        private void HighlightJoint(ArticulationBody joint)
        {
            if (joint == null)
                return;

            Transform visual = joint.transform;

            if (visual.childCount > 0)
                visual = visual.GetChild(0);

            Renderer[] renderers =
                visual.GetComponentsInChildren<Renderer>(true);

            foreach (Renderer renderer in renderers)
            {
                if (renderer == null)
                    continue;

                Material material = renderer.material;

                string property =
                    material.HasProperty("_BaseColor")
                    ? "_BaseColor"
                    : material.HasProperty("_Color")
                        ? "_Color"
                        : null;

                if (property == null)
                    continue;

                if (!originalColors.ContainsKey(renderer))
                {
                    originalColors.Add(
                        renderer,
                        material.GetColor(property)
                    );
                }

                material.SetColor(property, highLightColor);
            }
        }

        private void RestoreColors()
        {
            foreach (var entry in originalColors)
            {
                if (entry.Key == null)
                    continue;

                Material material = entry.Key.material;

                if (material.HasProperty("_BaseColor"))
                    material.SetColor("_BaseColor", entry.Value);
                else if (material.HasProperty("_Color"))
                    material.SetColor("_Color", entry.Value);
            }

            originalColors.Clear();
        }

        // ==========================================
        // INTERFACE
        // ==========================================

        private void OnGUI()
        {
            GUIStyle style = new GUIStyle(GUI.skin.label)
            {
                fontSize = 14,
                alignment = TextAnchor.UpperLeft
            };

            style.normal.textColor = Color.white;

            GUI.Label(
                new Rect(15, 10, 500, 25),
                "MYCOBOT 280 - CONTROLE",
                style
            );

            GUI.Label(
                new Rect(15, 35, 500, 25),
                "M:J1 | L:J2 | K:J3 | J:J4 | H:J5 | G:J6",
                style
            );

            GUI.Label(
                new Rect(15, 60, 500, 25),
                "O : Ouvrir pince | P : Fermer pince",
                style
            );

            GUI.Label(
                new Rect(15, 85, 500, 25),
                "Articulation sélectionnée : " +
                (selectedIndex >= 0 ? "J" + (selectedIndex + 1) : "Aucune"),
                style
            );

            GUI.Label(
                new Rect(15, 110, 500, 25),
                "SHIFT + touche : mouvement inverse",
                style
            );
        }

        private void OnDestroy()
        {
            RestoreColors();
        }
    }
}
