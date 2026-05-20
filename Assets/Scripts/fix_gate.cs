using System.IO;
using System.Linq;
using Scripts.Map;
using UnityEngine;

public class fix_gate : MonoBehaviour
{
    [RuntimeInitializeOnLoadMethod(RuntimeInitializeLoadType.AfterSceneLoad)]
    private static void ApplyGateRotations()
    {
        MapManager mapManager = FindObjectOfType<MapManager>();
        if (mapManager == null || Path.GetFileNameWithoutExtension(mapManager.fileName) != "terrain6_final")
        {
            return;
        }

        GameObject[] gateGroups = GameObject.FindGameObjectsWithTag("Target")
            .Reverse()
            .ToArray();

        if (gateGroups.Length == 0)
        {
            return;
        }

        float[] yRotations = { -21f, -9.6f, 0f, 7.1f, 32.5f, 80.4f, 124.2f, 165f, 180f, -172.1f, 172.7f, 148f, 108f, 71f, 38f, 29f, 15.8f, 0f, 0f, 0f, -8.4f, -36f, -51f, -62.8f, -48.7f, -10.9f, 32.1f, 78.7f, 135.8f, 168.7f, 180f };
        for (int i = 0; i < yRotations.Length && i < gateGroups.Length; i++)
        {
            gateGroups[i].transform.localRotation = Quaternion.Euler(0f, yRotations[i], 0f);
        }
    }
}
