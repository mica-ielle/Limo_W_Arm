
using UnityEngine;
using UnityEngine.UI;
using Unity.Robotics.ROSTCPConnector;
using RosMessageTypes.Sensor;

public class LimoCameraSubscriber : MonoBehaviour
{
    [Header("ROS - Camera du LIMO")]
    [SerializeField] private string imageTopic = "/image_raw";

    [Header("Affichage Unity")]
    [SerializeField] private RawImage displayScreen;

    [Header("Options")]
    [SerializeField] private bool flipVertical = true;

    private ROSConnection ros;
    private Texture2D texture;
    private Color32[] pixels;

    private uint currentWidth;
    private uint currentHeight;

    private bool warnedAboutEncoding;

    private void Start()
    {
        if (displayScreen == null)
        {
            Debug.LogError("[LIMO CAMERA] RawImage non assignée !");
            enabled = false;
            return;
        }

        ros = ROSConnection.GetOrCreateInstance();

        ros.Subscribe<ImageMsg>(imageTopic, ReceiveImage);

        Debug.Log("[LIMO CAMERA] Abonnement au topic : " + imageTopic);
    }

    private void ReceiveImage(ImageMsg img)
    {
        if (img == null || img.data == null)
            return;

        if (img.width == 0 || img.height == 0)
            return;

        int width = (int)img.width;
        int height = (int)img.height;

        string encoding = img.encoding.ToLowerInvariant();

        int channels;

        switch (encoding)
        {
            case "rgb8":
            case "bgr8":
                channels = 3;
                break;

            case "rgba8":
            case "bgra8":
                channels = 4;
                break;

            case "mono8":
                channels = 1;
                break;

            default:
                if (!warnedAboutEncoding)
                {
                    Debug.LogError(
                        "[LIMO CAMERA] Encodage non supporté : " +
                        encoding
                    );

                    warnedAboutEncoding = true;
                }
                return;
        }

        int sourceStep = (int)img.step;

        if (sourceStep < width * channels)
        {
            Debug.LogError("[LIMO CAMERA] Taille de ligne invalide.");
            return;
        }

        if (img.data.Length < sourceStep * height)
        {
            Debug.LogError("[LIMO CAMERA] Données image incomplètes.");
            return;
        }

        // Création ou redimensionnement de la texture
        if (texture == null ||
            currentWidth != img.width ||
            currentHeight != img.height)
        {
            if (texture != null)
                Destroy(texture);

            texture = new Texture2D(
                width,
                height,
                TextureFormat.RGBA32,
                false
            );

            texture.filterMode = FilterMode.Bilinear;
            texture.wrapMode = TextureWrapMode.Clamp;

            pixels = new Color32[width * height];

            currentWidth = img.width;
            currentHeight = img.height;

            displayScreen.texture = texture;

            Debug.Log(
                $"[LIMO CAMERA] Résolution : {width}x{height}"
            );
        }

        // Conversion des pixels ROS vers Unity
        for (int y = 0; y < height; y++)
        {
            int sourceRow = y * sourceStep;

            int destinationY = flipVertical
                ? height - 1 - y
                : y;

            for (int x = 0; x < width; x++)
            {
                int sourceIndex = sourceRow + x * channels;

                byte r, g, b, a = 255;

                switch (encoding)
                {
                    case "rgb8":
                        r = img.data[sourceIndex];
                        g = img.data[sourceIndex + 1];
                        b = img.data[sourceIndex + 2];
                        break;

                    case "bgr8":
                        b = img.data[sourceIndex];
                        g = img.data[sourceIndex + 1];
                        r = img.data[sourceIndex + 2];
                        break;

                    case "rgba8":
                        r = img.data[sourceIndex];
                        g = img.data[sourceIndex + 1];
                        b = img.data[sourceIndex + 2];
                        a = img.data[sourceIndex + 3];
                        break;

                    case "bgra8":
                        b = img.data[sourceIndex];
                        g = img.data[sourceIndex + 1];
                        r = img.data[sourceIndex + 2];
                        a = img.data[sourceIndex + 3];
                        break;

                    default: // mono8
                        r = g = b = img.data[sourceIndex];
                        break;
                }

                int destinationIndex =
                    destinationY * width + x;

                pixels[destinationIndex] =
                    new Color32(r, g, b, a);
            }
        }

        texture.SetPixels32(pixels);
        texture.Apply(false);
    }

    private void OnDestroy()
    {
        if (texture != null)
            Destroy(texture);
    }
}
