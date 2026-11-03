
using UnityEngine;

// Version passive pour la synchronisation Gazebo -> Unity.
// Le déplacement de la racine est géré par RosLimoBidirectional.
[DefaultExecutionOrder(-200)]
public class LimoDriveController : MonoBehaviour
{
    [Header("Mode de synchronisation")]
    [Tooltip("Activer pour laisser Gazebo être l'unique référence de déplacement.")]
    public bool followGazebo = true;

    [Header("Diagnostic")]
    public bool showStatus = true;

    private ArticulationBody rootBody;

    void Awake()
    {
        if (!followGazebo)
        {
            Debug.LogWarning(
                "[LIMO] followGazebo est désactivé. " +
                "Ce contrôleur passif ne pilotera pas les roues."
            );
            return;
        }

        // Rechercher l'ArticulationBody racine.
        ArticulationBody[] bodies =
            GetComponentsInChildren<ArticulationBody>(true);

        foreach (ArticulationBody body in bodies)
        {
            if (body != null && body.isRoot)
            {
                rootBody = body;
                break;
            }
        }

        if (rootBody == null)
        {
            Debug.LogWarning(
                "[LIMO] Aucun ArticulationBody racine trouvé. " +
                "La synchronisation Transform reste possible."
            );
        }
        else
        {
            // Empêcher les forces physiques de déplacer la racine.
            rootBody.immovable = true;
            rootBody.linearVelocity = Vector3.zero;
            rootBody.angularVelocity = Vector3.zero;

            if (showStatus)
            {
                Debug.Log(
                    "[LIMO] Contrôleur passif activé. " +
                    "Gazebo pilote la pose du robot."
                );
            }
        }
    }

    void FixedUpdate()
    {
        if (!followGazebo || rootBody == null)
            return;

        // Aucune commande moteur et aucune correction de position ici.
        // RosLimoBidirectional applique la pose reçue sur /odom.
    }
}