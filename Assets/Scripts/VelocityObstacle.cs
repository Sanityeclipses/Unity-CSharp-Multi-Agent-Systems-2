using System.Collections.Generic;
using UnityEngine;
using Vector2 = UnityEngine.Vector2;
using Vector3 = UnityEngine.Vector3;


public class VelocityObstacle
{
    public bool skipCandidateFanEdges = true;

    public float neighbourRadius = 70f;
    public float agentRadius = 3f;
    public float obstacleRadius = 3f;
    public float timeHorizon = 10f;
    public int angleResolution = 8;
    public int velocityResolution = 10;
    public int velocityStart = 0;
    public float drawSize = 0.3f;
    public float pathWeight = 0.01f;
    public float maxSpeed = 50f;
    public bool availableVelocitiesDebug = false;
    public float maxAngleDiffRadians = Mathf.PI / 6f;

    public float candidateFanHalfAngleRadians = Mathf.PI / 2f;
    public Rigidbody[] GetNeighboursInRadius(GameObject owner, GameObject[] otherCars, float radius)
    {

        List<Rigidbody> neighbours = new List<Rigidbody>();

        for (int i = 0; i < otherCars.Length; i++)
        {
            if (otherCars[i] == owner)
            {
                continue;
            }
            AIP1TrafficCar trafficCar = otherCars[i].GetComponent<AIP1TrafficCar>();
            if (trafficCar != null && trafficCar.HasReachedGoal())
            {
                continue;
            }

            float dist = Vector3.Distance(otherCars[i].transform.position, owner.transform.position);
            if (dist <= radius)
            {
                Rigidbody neighbourRigidbody = otherCars[i].GetComponent<Rigidbody>();
                if (neighbourRigidbody != null)
                {
                    neighbours.Add(neighbourRigidbody);
                }
            }
        }

        return neighbours.ToArray();
    }

    public GameObject[] GetObstaclesInRadius(Transform ownerTransform, GameObject[] obstacles, float radius)
    {
        List<GameObject> neighbours = new List<GameObject>();

        for (int i = 0; i < obstacles.Length; i++)
        {
            float dist = Vector3.Distance(obstacles[i].transform.position, ownerTransform.position);
            if (dist <= radius)
            {
                neighbours.Add(obstacles[i]);
            }
        }

        return neighbours.ToArray();
    }

    public Vector3 RVOUpdate(
        Transform ownerTransform,
        Vector3 currentVelocity,
        Vector3 currentPosition,
        Vector3 preferredVelocity,
        Rigidbody[] vehicles,
        GameObject[] obstacles)
    {
        float currentTurnAngle = Mathf.Atan2(currentVelocity.z, currentVelocity.x);
        List<VO> allVO = new List<VO>();

        foreach (Rigidbody vehicle in vehicles)
        {
            Vector3 obstaclePosition = vehicle.position;
            Vector3 obstacleVelocity = vehicle.velocity;

            Vector3 translationBA = (obstacleVelocity + currentVelocity) / 2f;
            float distanceBA = Vector3.Distance(obstaclePosition, currentPosition);
            if (distanceBA < agentRadius + obstacleRadius)
            {
                distanceBA = agentRadius + obstacleRadius;
            }
            // adjust

            Vector3 relativeObstaclePosition = obstaclePosition - currentPosition;
            float thetaBA = Mathf.Atan2(relativeObstaclePosition.z, relativeObstaclePosition.x);
            float thetaBADiff = Mathf.Asin((agentRadius + obstacleRadius) / distanceBA);
            thetaBADiff = Mathf.Min(thetaBADiff, maxAngleDiffRadians);
            float thetaBALeft = thetaBA + thetaBADiff;
            float thetaBARight = thetaBA - thetaBADiff;

            allVO.Add(new VO(
                translationBA,
                thetaBALeft,
                thetaBARight,
                obstaclePosition,
                agentRadius + obstacleRadius,
                "vehicle"
            ));
        }

        foreach (GameObject obstacle in obstacles)
        {
            MeshCollider objectMesh = obstacle.GetComponentInParent<MeshCollider>();
            if (objectMesh == null)
            {
                continue;
            }

            Vector3 obstaclePosition = obstacle.transform.position;
            Bounds objectBounds = objectMesh.bounds;
            float objectSizeFromThisDirection =
                Vector3.Distance(objectBounds.ClosestPoint(currentPosition), obstaclePosition) + 2f;

            //Vector3 translationBA = currentVelocity;
            Vector3 translationBA = Vector3.zero;

            float distanceBA = Vector3.Distance(obstaclePosition, currentPosition);
            if (distanceBA < agentRadius + objectSizeFromThisDirection)
            {
                distanceBA = agentRadius + objectSizeFromThisDirection;
            }

            Vector3 relativeObstaclePosition = obstaclePosition - currentPosition;
            float thetaBA = Mathf.Atan2(relativeObstaclePosition.z, relativeObstaclePosition.x);
            float thetaBADiff = Mathf.Asin((agentRadius + objectSizeFromThisDirection) / distanceBA);
            thetaBADiff = Mathf.Min(thetaBADiff, maxAngleDiffRadians);
            float thetaBALeft = thetaBA + thetaBADiff;
            float thetaBARight = thetaBA - thetaBADiff;

            allVO.Add(new VO(
                translationBA,
                thetaBALeft,
                thetaBARight,
                obstaclePosition,
                agentRadius + objectSizeFromThisDirection,
                "obstacle"
            ));
        }

        return FindIntersectVelocity(ownerTransform, currentPosition, currentTurnAngle, preferredVelocity, allVO);
    }

    private Vector3 FindIntersectVelocity(
        Transform ownerTransform,
        Vector3 currentPosition,
        float currentTurnAngle,
        Vector3 preferredVelocity,
        List<VO> allVO)
    {
        List<Vector3> suitableVelocities = new List<Vector3>();
        List<float> suitableVelocitiesHCost = new List<float>();
        List<Vector3> unsuitableVelocities = new List<Vector3>();
        List<float> unsuitableVelocitiesHCost = new List<float>();

        for (int i = -angleResolution; i < angleResolution; i++)
        {
            if (skipCandidateFanEdges && Mathf.Abs(i) >= angleResolution - 1)
            {
                continue;
            }

            float theta = Mathf.Atan2(ownerTransform.forward.z, ownerTransform.forward.x)
    + i * candidateFanHalfAngleRadians / angleResolution;

            for (int j = velocityStart; j < velocityResolution; j++)
            {
                float radius = j * maxSpeed / velocityResolution;
                Vector3 newVelocity = new Vector3(
                    radius * Mathf.Cos(theta),
                    preferredVelocity.y,
                    radius * Mathf.Sin(theta)
                );

                (bool suitable, float hCost) =
                    CheckVelocity(ownerTransform, allVO, newVelocity, currentPosition, currentTurnAngle);

                if (suitable)
                {
                    suitableVelocities.Add(newVelocity);
                    suitableVelocitiesHCost.Add(hCost);
                }
                else
                {
                    unsuitableVelocities.Add(newVelocity);
                    unsuitableVelocitiesHCost.Add(hCost);
                }

                if (availableVelocitiesDebug)
                {
                    Color drawColor = suitable ? Color.cyan : Color.gray;
                    DrawVelocityCross(ownerTransform.position, newVelocity, drawColor);
                }
            }
        }
        // // Also sample a smaller reverse fan. This gives RVO a way to back out
        // // when forward velocities are blocked.
        // Vector3 reverseForward = -ownerTransform.forward;
        // float reverseBaseTheta = Mathf.Atan2(reverseForward.z, reverseForward.x);
        // float reverseMaxSpeed = maxSpeed * 0.4f;

        // for (int i = -angleResolution / 2; i <= angleResolution / 2; i++)
        // {
        //     float theta = reverseBaseTheta + i * Mathf.PI / (4f * angleResolution);

        //     for (int j = velocityStart; j < velocityResolution; j++)
        //     {
        //         float radius = j * reverseMaxSpeed / velocityResolution;
        //         Vector3 newVelocity = new Vector3(
        //             radius * Mathf.Cos(theta),
        //             preferredVelocity.y,
        //             radius * Mathf.Sin(theta)
        //         );

        //         (bool suitable, float hCost) =
        //             CheckVelocity(ownerTransform, allVO, newVelocity, currentPosition, currentTurnAngle);

        //         if (suitable)
        //         {
        //             suitableVelocities.Add(newVelocity);
        //             suitableVelocitiesHCost.Add(hCost);
        //         }
        //         else
        //         {
        //             unsuitableVelocities.Add(newVelocity);
        //             unsuitableVelocitiesHCost.Add(hCost);
        //         }

        //         if (availableVelocitiesDebug)
        //         {
        //             Color drawColor = suitable ? Color.cyan : Color.gray;
        //             DrawVelocityCross(ownerTransform.position, newVelocity, drawColor);
        //         }
        //     }
        // }
        if (suitableVelocities.Count > 0)
        {
            float minCost = float.MaxValue;
            Vector3 usedVelocity = suitableVelocities[0];

            for (int i = 0; i < suitableVelocities.Count; i++)
            {
                Vector3 velocity = suitableVelocities[i];
                float cost = pathWeight * Vector3.Distance(velocity, preferredVelocity)
                    + (1f - pathWeight) * suitableVelocitiesHCost[i];

                if (cost < minCost)
                {
                    minCost = cost;
                    usedVelocity = velocity;
                }
            }

            if (availableVelocitiesDebug)
            {
                DrawVelocityCross(ownerTransform.position, usedVelocity, Color.red);
            }

            return usedVelocity;
        }

        return FindLeastBadVelocity(ownerTransform, currentPosition, currentTurnAngle, allVO, unsuitableVelocities, unsuitableVelocitiesHCost);
    }

    private Vector3 FindLeastBadVelocity(
        Transform ownerTransform,
        Vector3 currentPosition,
        float currentTurnAngle,
        List<VO> allVO,
        List<Vector3> unsuitableVelocities,
        List<float> unsuitableVelocitiesHCost)
    {
        Vector3 newVelocity = Vector3.zero;
        (_, float hCost) = CheckVelocity(ownerTransform, allVO, newVelocity, currentPosition, currentTurnAngle, false);
        unsuitableVelocities.Add(newVelocity);
        unsuitableVelocitiesHCost.Add(hCost);

        newVelocity = maxSpeed * -ownerTransform.forward;
        (_, hCost) = CheckVelocity(ownerTransform, allVO, newVelocity, currentPosition, currentTurnAngle, false);
        unsuitableVelocities.Add(newVelocity);
        unsuitableVelocitiesHCost.Add(hCost);

        float minCost = float.MaxValue;
        Vector3 usedVelocity = unsuitableVelocities[0];

        for (int i = 0; i < unsuitableVelocities.Count; i++)
        {
            if (unsuitableVelocitiesHCost[i] < minCost)
            {
                minCost = unsuitableVelocitiesHCost[i];
                usedVelocity = unsuitableVelocities[i];
            }
        }

        if (availableVelocitiesDebug)
        {
            Debug.DrawLine(ownerTransform.position - ownerTransform.forward + 3f * Vector3.up,
                ownerTransform.position + ownerTransform.forward + 3f * Vector3.up, Color.yellow);
            Debug.DrawLine(ownerTransform.position - ownerTransform.right + 3f * Vector3.up,
                ownerTransform.position + ownerTransform.right + 3f * Vector3.up, Color.yellow);
            DrawVelocityCross(ownerTransform.position, usedVelocity, Color.red);
        }

        return usedVelocity;
    }

    private (bool, float) CheckVelocity(
        Transform ownerTransform,
        List<VO> allVO,
        Vector3 newVelocity,
        Vector3 currentPosition,
        float currentTurnAngle,
        bool useModel = false)
    {
        Vector3 motionVelocity;
        if (useModel)
        {
            float thetadot = 0f;
            if (newVelocity.x != 0f)
            {
                thetadot = newVelocity.magnitude * (newVelocity.z / newVelocity.x) / agentRadius;
            }

            float xdot = newVelocity.magnitude * Mathf.Cos(currentTurnAngle + thetadot);
            float zdot = newVelocity.magnitude * Mathf.Sin(currentTurnAngle + thetadot);
            motionVelocity = new Vector3(xdot, 0f, zdot);
        }
        else
        {
            motionVelocity = newVelocity;
        }

        if (motionVelocity.sqrMagnitude <= 0.0001f)
        {
            return (true, 0f);
        }

        RaycastHit hitInfo;
        if (Physics.Raycast(ownerTransform.position, motionVelocity.normalized, out hitInfo, motionVelocity.magnitude))
        {
            return (false, float.MaxValue);
        }

        bool suitable = true;
        float hCost = 0f;

        foreach (VO newVO in allVO)
        {
            Vector3 difference = motionVelocity - newVO.translationBA;
            float thetaDifference = Mathf.Atan2(difference.z, difference.x);
            float distanceToCollision = Mathf.Max(
                newVO.totalRadius,
                Vector3.Distance(newVO.obstaclePosition, currentPosition + motionVelocity) - newVO.totalRadius
            );

            hCost += 1f / Mathf.Abs(distanceToCollision);

            if (IsBetween(thetaDifference, newVO.thetaLeft, newVO.thetaRight)
                && distanceToCollision / motionVelocity.magnitude <= timeHorizon)
            {
                suitable = false;
                break;
            }
        }

        return (suitable, hCost);
    }

    private bool IsBetween(float thetaCheck, float thetaLeft, float thetaRight)
    {
        float angleThreshold = 0.1f;

        if (Mathf.Abs(thetaRight - thetaLeft) <= Mathf.PI)
        {
            if (thetaRight <= thetaCheck && thetaCheck <= thetaLeft)
            {
                return thetaRight - angleThreshold <= thetaCheck && thetaCheck <= thetaLeft + angleThreshold;
            }

            return false;
        }

        if (thetaLeft < 0f && thetaRight > 0f)
        {
            thetaLeft += 2f * Mathf.PI;
            if (thetaCheck < 0f)
            {
                thetaCheck += 2f * Mathf.PI;
            }

            return thetaRight <= thetaCheck && thetaCheck <= thetaLeft;
        }

        thetaRight += 2f * Mathf.PI;
        if (thetaCheck < 0f)
        {
            thetaCheck += 2f * Mathf.PI;
        }

        return thetaLeft <= thetaCheck && thetaCheck <= thetaRight;
    }

    private void DrawVelocityCross(Vector3 origin, Vector3 velocity, Color color)
    {
        Vector3 drawBuffer = new Vector3(drawSize, 0f, drawSize);
        Debug.DrawLine(origin + velocity - drawBuffer + 3f * Vector3.up,
            origin + velocity + drawBuffer + 3f * Vector3.up, color);
        drawBuffer.Set(-drawBuffer.x, drawBuffer.y, drawBuffer.z);
        Debug.DrawLine(origin + velocity - drawBuffer + 3f * Vector3.up,
            origin + velocity + drawBuffer + 3f * Vector3.up, color);
    }
}
