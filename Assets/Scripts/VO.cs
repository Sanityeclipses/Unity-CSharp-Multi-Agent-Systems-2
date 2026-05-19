using UnityEngine;

// --- VELOCITY OBSTACLES ---
#region
// the velocity obstacles for obstacle avoidance
public class VO
{
    public Vector3 translationBA;
    public float thetaLeft;
    public float thetaRight;
    public Vector3 obstaclePosition;
    public float totalRadius;
    public string type;

    public VO(Vector3 translationBA, float thetaLeft, float thetaRight, Vector3 obstaclePosition, float totalRadius, string type)
    {
        this.translationBA = translationBA;
        this.thetaLeft = thetaLeft;
        this.thetaRight = thetaRight;
        this.obstaclePosition = obstaclePosition;
        this.totalRadius = totalRadius;
        this.type = type;
    }
}
#endregion