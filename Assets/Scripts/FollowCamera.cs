
using UnityEngine;

public class FollowCamera : MonoBehaviour
{
    public Transform target;
    public Vector3 offset = new Vector3(0f, 1.0f, -1.8f);
    public float smooth = 5f;

    void LateUpdate()
    {
        if (target == null) return;
        Vector3 wanted = target.TransformPoint(offset);
        transform.position = Vector3.Lerp(transform.position, wanted, smooth * Time.deltaTime);
        transform.LookAt(target.position + Vector3.up * 0.1f);
    }
}