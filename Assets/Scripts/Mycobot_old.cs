
using System.Collections.Generic;
using UnityEngine;

namespace Unity.Robotics.UrdfImporter.Control
{
    public class My_Cobot_Controller : MonoBehaviour
    {
        [Header("Configuration du robot")]
        [Tooltip("Vitesse de déplacement des articulations en degrés/seconde")]
        public float speed = 20f;

        [Tooltip("Couple maximal appliqué aux articulations")]
        public float forceLimit = 100f;

        [Tooltip("Rigidité du contrôleur")]
        public float stiffness = 10000f;

        [Tooltip("Amortissement du contrôleur")]
        public float damping = 100f;

        [Header("Sélection")]
        public int selectedIndex = 0;
        public string selectedJoint;

        [Header("Visualisation")]
        public Color highLightColor = Color.red;

        private readonly List<ArticulationBody> articulationChain =
            new List<ArticulationBody>();

        private readonly List<Renderer> highlightedRenderers =
            new List<Renderer>();

        private readonly List<Color> previousColors =
            new List<Color>();

        private int previousIndex = -1;

        private void Start()
        {
            InitializeRobot();
        }

        private void InitializeRobot()
        {
            articulationChain.Clear();

            ArticulationBody[] bodies =
                GetComponentsInChildren<ArticulationBody>(true);

            foreach (ArticulationBody body in bodies)
            {
                // Ignorer les articulations fixes.
                if (body.jointType == ArticulationJointType.FixedJoint)
                    continue;

                articulationChain.Add(body);

                // Configuration du contrôleur de position.
                ArticulationDrive drive = body.xDrive;

                drive.stiffness = stiffness;
                drive.damping = damping;
                drive.forceLimit = forceLimit;

                body.xDrive = drive;

                body.jointFriction = 0.5f;
                body.angularDamping = 5f;
            }

            if (articulationChain.Count == 0)
            {
                Debug.LogError(
                    "[myCobot] Aucune articulation mobile détectée."
                );
                return;
            }

            selectedIndex = Mathf.Clamp(
                selectedIndex,
                0,
                articulationChain.Count - 1
            );

            SelectJoint(selectedIndex);

            Debug.Log(
                "[myCobot] Robot initialisé : " +
                articulationChain.Count +
                " articulations mobiles détectées."
            );
        }

        private void Update()
        {
            if (articulationChain.Count == 0)
                return;

            // Sélection des articulations.
            if (Input.GetKeyDown(KeyCode.RightArrow))
            {
                SelectJoint(selectedIndex + 1);
            }

            if (Input.GetKeyDown(KeyCode.LeftArrow))
            {
                SelectJoint(selectedIndex - 1);
            }

            // Arrêt : la cible reste à sa dernière position.
            if (Input.GetKey(KeyCode.Space))
                return;

            // Déplacement articulaire.
            float direction = 0f;

            if (Input.GetKey(KeyCode.UpArrow))
                direction = 1f;

            if (Input.GetKey(KeyCode.DownArrow))
                direction = -1f;

            if (direction != 0f)
            {
                MoveSelectedJoint(direction);
            }
        }

        private void SelectJoint(int index)
        {
            if (articulationChain.Count == 0)
                return;

            index = (index + articulationChain.Count)
                    % articulationChain.Count;

            RestorePreviousColor();

            selectedIndex = index;
            previousIndex = index;

            ArticulationBody joint = articulationChain[selectedIndex];

            selectedJoint = joint.name;

            HighlightJoint(joint);

            Debug.Log(
                "[myCobot] Articulation sélectionnée : " +
                selectedJoint +
                " (" + selectedIndex + ")"
            );
        }

        private void MoveSelectedJoint(float direction)
        {
            ArticulationBody joint =
                articulationChain[selectedIndex];

            ArticulationDrive drive = joint.xDrive;

            // Calcul de la nouvelle position cible.
            float newTarget = drive.target +
                              direction * speed * Time.deltaTime;

            // Respect des limites de l'articulation.
            newTarget = Mathf.Clamp(
                newTarget,
                drive.lowerLimit,
                drive.upperLimit
            );

            drive.target = newTarget;

            joint.xDrive = drive;
        }

        private void HighlightJoint(ArticulationBody joint)
        {
            Transform visualTransform = joint.transform;

            // Utiliser le premier enfant lorsqu'il existe.
            if (joint.transform.childCount > 0)
            {
                visualTransform = joint.transform.GetChild(0);
            }

            Renderer[] renderers =
                visualTransform.GetComponentsInChildren<Renderer>(true);

            foreach (Renderer renderer in renderers)
            {
                if (renderer == null || renderer.sharedMaterial == null)
                    continue;

                Material material = renderer.material;

                if (!material.HasProperty("_Color"))
                    continue;

                highlightedRenderers.Add(renderer);
                previousColors.Add(material.color);

                material.color = highLightColor;
            }
        }

        private void RestorePreviousColor()
        {
            for (int i = 0; i < highlightedRenderers.Count; i++)
            {
                Renderer renderer = highlightedRenderers[i];

                if (renderer == null)
                    continue;

                Material material = renderer.material;

                if (material.HasProperty("_Color"))
                {
                    material.color = previousColors[i];
                }
            }

            highlightedRenderers.Clear();
            previousColors.Clear();
        }

        private void OnGUI()
        {
            if (articulationChain.Count == 0)
                return;

            GUIStyle style = new GUIStyle(GUI.skin.label);

            style.alignment = TextAnchor.UpperCenter;
            style.fontSize = 14;
            style.normal.textColor = Color.white;

            GUI.Label(
                new Rect(10, 10, Screen.width - 20, 25),
                "myCobot 280 - Contrôle articulaire",
                style
            );

            GUI.Label(
                new Rect(10, 35, Screen.width - 20, 25),
                "Articulation : " + selectedJoint +
                " (" + (selectedIndex + 1) +
                "/" + articulationChain.Count + ")",
                style
            );

            GUI.Label(
                new Rect(10, 60, Screen.width - 20, 25),
                "Gauche/Droite : sélection | Haut/Bas : mouvement",
                style
            );

            GUI.Label(
                new Rect(10, 85, Screen.width - 20, 25),
                "Espace : arrêt | Vitesse : " + speed + " deg/s",
                style
            );
        }

        private void OnDestroy()
        {
            RestorePreviousColor();
        }
    }
}
