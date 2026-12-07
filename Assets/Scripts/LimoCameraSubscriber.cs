using UnityEngine;
using UnityEngine.UI;
using Unity.Robotics.ROSTCPConnector;
using RosMessageTypes.Sensor;

public class LimoCameraSubscriber : MonoBehaviour
{
    [Header("ROS - Caméra du LIMO")]
    [SerializeField] private string imageTopic = "/camera/color/image_raw";
    [SerializeField] private bool compressed;

    [Header("Affichage")]
    [SerializeField] private RawImage displayScreen;
    [SerializeField] private bool flipVertical = true;
    [SerializeField, Min(0.1f)] private float frameTimeout = 2f;

    private ImageMsg pendingRaw;
    private CompressedImageMsg pendingCompressed;
    private Texture2D texture;
    private Color32[] pixels;
    private Rect originalUv;
    private Vector2 displayBounds;
    private float lastFrameTime;
    private float nextWarningTime;
    private bool waitingWarning;

    private void Start()
    {
        if (displayScreen == null || string.IsNullOrWhiteSpace(imageTopic))
        {
            Debug.LogError("[LIMO CAMERA] Assigner un RawImage et un topic ROS.", this);
            enabled = false;
            return;
        }

        originalUv = displayScreen.uvRect;
        displayBounds = displayScreen.rectTransform.sizeDelta;
        displayScreen.enabled = false;
        lastFrameTime = Time.unscaledTime;

        var ros = ROSConnection.GetOrCreateInstance();
        if (compressed)
            ros.Subscribe<CompressedImageMsg>(imageTopic, ReceiveCompressed);
        else
            ros.Subscribe<ImageMsg>(imageTopic, ReceiveRaw);
    }

    private void ReceiveRaw(ImageMsg image)
    {
        if (isActiveAndEnabled)
            pendingRaw = image;
    }

    private void ReceiveCompressed(CompressedImageMsg image)
    {
        if (isActiveAndEnabled)
            pendingCompressed = image;
    }

    private void LateUpdate()
    {
        bool decoded = false;
        if (pendingRaw != null)
        {
            var frame = pendingRaw;
            pendingRaw = null;
            decoded = DecodeRaw(frame);
        }
        else if (pendingCompressed != null)
        {
            var frame = pendingCompressed;
            pendingCompressed = null;
            decoded = DecodeCompressed(frame);
        }

        if (decoded)
        {
            ShowFrame();
            lastFrameTime = Time.unscaledTime;
            waitingWarning = false;
        }
        else if (Time.unscaledTime - lastFrameTime >= frameTimeout && !waitingWarning)
        {
            displayScreen.enabled = false;
            waitingWarning = true;
            Warn($"Aucune image exploitable sur {imageTopic}.");
        }
    }

    private bool DecodeRaw(ImageMsg image)
    {
        string encoding = image.encoding?.ToLowerInvariant();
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
            case "8uc1":
                channels = 1;
                break;
            default:
                Warn($"Encodage non pris en charge sur {imageTopic} ({image.encoding}).");
                return false;
        }

        int maxSize = SystemInfo.maxTextureSize;
        if (image.width == 0 || image.height == 0 ||
            image.width > maxSize || image.height > maxSize ||
            (long)image.width * image.height > int.MaxValue ||
            image.data == null ||
            image.step < (long)image.width * channels ||
            (long)image.step * image.height > image.data.Length)
        {
            Warn($"Dimensions, pas de ligne ou longueur de données invalides sur {imageTopic}.");
            return false;
        }

        int width = (int)image.width;
        int height = (int)image.height;
        if (texture == null || texture.width != width || texture.height != height)
        {
            if (texture != null)
                Destroy(texture);
            texture = CreateTexture(width, height);
            pixels = new Color32[width * height];
        }

        CopyPixels(image.data, width, height, (int)image.step, channels,
            encoding == "bgr8" || encoding == "bgra8", pixels);
        texture.SetPixels32(pixels);
        texture.Apply(false);
        return true;
    }

    internal static void CopyPixels(byte[] data, int width, int height, int step,
        int channels, bool bgr, Color32[] destination)
    {
        int destinationIndex = 0;
        for (int y = 0; y < height; y++)
        {
            int source = y * step;
            for (int x = 0; x < width; x++, source += channels)
            {
                if (channels == 1)
                {
                    byte value = data[source];
                    destination[destinationIndex++] = new Color32(value, value, value, 255);
                }
                else
                {
                    byte red = data[source + (bgr ? 2 : 0)];
                    byte green = data[source + 1];
                    byte blue = data[source + (bgr ? 0 : 2)];
                    byte alpha = channels == 4 ? data[source + 3] : (byte)255;
                    destination[destinationIndex++] = new Color32(red, green, blue, alpha);
                }
            }
        }
    }

    private bool DecodeCompressed(CompressedImageMsg image)
    {
        byte[] data = image.data;
        if (data == null || data.Length == 0)
            return false;

        if (texture == null)
            texture = CreateTexture(2, 2);

        if (ImageConversion.LoadImage(texture, data, false))
            return true;

        Warn($"Image JPEG ou PNG invalide sur {imageTopic} ({image.format}).");
        return false;
    }

    private static Texture2D CreateTexture(int width, int height)
    {
        return new Texture2D(width, height, TextureFormat.RGBA32, false)
        {
            filterMode = FilterMode.Bilinear,
            wrapMode = TextureWrapMode.Clamp
        };
    }

    private void ShowFrame()
    {
        if (displayScreen.texture != texture || !displayScreen.enabled)
        {
            displayScreen.texture = texture;
            Rect uv = originalUv;
            // Une image brute commence en haut, contrairement à la texture décodée.
            if (flipVertical != compressed)
            {
                uv.y += uv.height;
                uv.height = -uv.height;
            }
            displayScreen.uvRect = uv;
            displayScreen.enabled = true;
        }

        RectTransform frame = displayScreen.rectTransform;
        if (frame.anchorMin == frame.anchorMax && displayBounds.x > 0f && displayBounds.y > 0f)
        {
            float scale = Mathf.Min(displayBounds.x / texture.width, displayBounds.y / texture.height);
            var size = new Vector2(texture.width * scale, texture.height * scale);
            if (frame.sizeDelta != size)
                frame.sizeDelta = size;
        }
    }

    private void Warn(string message)
    {
        if (Time.unscaledTime < nextWarningTime)
            return;

        nextWarningTime = Time.unscaledTime + 5f;
        Debug.LogWarning("[LIMO CAMERA] " + message, this);
    }

    private void OnDisable()
    {
        pendingRaw = null;
        pendingCompressed = null;
        if (displayScreen != null)
            displayScreen.enabled = false;
    }

    private void OnDestroy()
    {
        if (texture != null)
            Destroy(texture);
    }
}
