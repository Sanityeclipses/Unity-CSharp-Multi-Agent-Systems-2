using System.Collections.Generic;
using UnityEngine;
using Imported.StandardAssets.Vehicles.Car.Scripts;
using Scripts.Map;
using Scripts.Game;
using System.Linq;
using Unity.Profiling;
using UnityEngine.Analytics;


[RequireComponent(typeof(CarController))]
public class AIP3FormationCar : MonoBehaviour
{

    private AStar pathPlanner;
    private CarController m_Car; // the car controller we want to use
    private GameObject[] m_OtherCars;
    [Header("Information about car")]
    private int carNumber;
    private MapManager mapManager;
    [Header("Controller")]
    [SerializeField]
    Rigidbody my_rigidbody;
    private float speedLogTimer = 0f;

    List<Vector3> waypoints = new List<Vector3>();
    List<Node> classNodes;
    public bool hasPassedCurrentGate = false;
    List<Vector3> fullPath = new List<Vector3>();
    private BoxCollider carCollider;
    float next_taget_index = 6f;
    private Vector3 targetPos;
    private Vector3 Old_targetPos;
    float k_p = 2f;
    float k_d = 1f;
    float breaking_distance = 0.70f;

    [Header("Pathfinding")]
    [SerializeField]

    CarController leader;
    Vector3 gatePosition;
    [Header("Virtual Structure")]
    int leaderNumber = 2; // from left to right 2 4 0 3 1
    private int targetIndex = 0;
    List<int> gatePathIndices = new List<int>();

    private int currentGateIndex = 0;

    private void Start()

    {
        // get the car controller and rigidbody
        m_Car = GetComponent<CarController>();
        my_rigidbody = GetComponent<Rigidbody>();
        carCollider = gameObject.transform
            .Find("Colliders/ColliderBottom")
            .gameObject
            .GetComponent<BoxCollider>();
        //Debug.Log("carCollider = " + carCollider);
        mapManager = FindObjectOfType<MapManager>();

        // get the obstacle map
        ObstacleMapManager m_ObstacleMapManager = FindObjectOfType<ObstacleMapManager>();
        ObstacleMap obstacleMap = m_ObstacleMapManager.ObstacleMap;

        // update list of cars
        m_OtherCars = GameObject.FindGameObjectsWithTag("Player").OrderBy(car => car.transform.position.x).ToArray();


        // find the index of this car
        for (int i = 0; i < m_OtherCars.Length; i++)
        {
            if (m_Car == m_OtherCars[i].GetComponent<CarController>())
            {
                carNumber = i;
            }
            // show car number----------------------------------------------
            GameObject label = new GameObject("CarNumberLabel");
            label.transform.SetParent(m_OtherCars[i].transform);
            label.transform.localPosition = new Vector3(0f, 3f, 0f);
            label.transform.localRotation = Quaternion.Euler(90f, 0f, 0f);


            TextMesh text_nr = label.AddComponent<TextMesh>();
            text_nr.text = (i + 1).ToString(); // shows 1, 2, 3...
            text_nr.characterSize = 2.0f;
            text_nr.anchor = TextAnchor.MiddleCenter;
            text_nr.alignment = TextAlignment.Center;
            text_nr.color = Color.blue;
        }

        // get the leader car
        leader = m_OtherCars[leaderNumber].GetComponent<CarController>();

        // show the leader
        GameObject leaderLabel = new GameObject("LeaderLabel");
        leaderLabel.transform.SetParent(leader.transform);
        leaderLabel.transform.localPosition = new Vector3(0f, 3f, 0f);
        leaderLabel.transform.localRotation = Quaternion.identity;

        TextMesh text = leaderLabel.AddComponent<TextMesh>();
        text.text = "Leader";
        text.characterSize = 1.2f;
        text.anchor = TextAnchor.MiddleCenter;
        text.alignment = TextAlignment.Center;
        text.color = Color.red;

        //  the list of gate groups and individual gates
        var gateGroups = GameObject.FindGameObjectsWithTag("Target").ToList();
        gateGroups.Reverse();

        for (int i = 0; i < gateGroups.Count; i++)
        {
            GameObject gateGroup = gateGroups[i];

            for (int j = 0; j < gateGroup.transform.childCount; j++)
            {
                Transform gate = gateGroup.transform.GetChild(j);

                GameObject label = new GameObject("GateLabel");
                label.transform.SetParent(gate);
                label.transform.localPosition = new Vector3(0f, 2f, 0f);
                label.transform.localRotation = Quaternion.Euler(90f, 0f, 0f);

                TextMesh txt = label.AddComponent<TextMesh>();
                txt.text = "G" + (i + 1) + "-" + (j + 1);
                txt.characterSize = 1.5f;
                txt.anchor = TextAnchor.MiddleCenter;
                txt.alignment = TextAlignment.Center;
                txt.color = Color.yellow;
            }

        }

        float gateHalfWidth = 3.5f;

        Vector3 startPosition = transform.position;
        waypoints.Add(startPosition);
        float gateApproachDistance = 2.0f;
        float gateExitDistance = 2.0f;
        // Determine the gate number based on the car number (i)
        foreach (GameObject gateGroup in gateGroups)
        {
            Transform gate = gateGroup.transform.GetChild(carNumber);
            Vector3 gateCenter = gate.position - gate.right * gateHalfWidth;
            Vector3 dirA = gate.forward.normalized;
            Vector3 dirB = -gate.forward.normalized;
            Vector3 incoming = (gateCenter - waypoints[waypoints.Count - 1]).normalized;

            Vector3 gatePassDirection = Vector3.Dot(incoming, dirA) > Vector3.Dot(incoming, dirB)
     ? dirA
     : dirB;

            Vector3 beforeGate = gateCenter - gatePassDirection * gateApproachDistance;
            Vector3 afterGate = gateCenter + gatePassDirection * gateExitDistance;


            waypoints.Add(beforeGate);
            //waypoints.Add(gateCenter);
            waypoints.Add(afterGate);
        }


        for (int i = 0; i < waypoints.Count - 1; i++)
        {
            Vector3 segmentStart = mapManager.grid.WorldToLocal(waypoints[i]);
            Vector3 segmentGoal = mapManager.grid.WorldToLocal(waypoints[i + 1]);
            bool isFirstSegment = i == 0;
            bool isLastSegment = i == waypoints.Count - 2;

            AStar pathPlanner = new AStar(
                mapManager,
                obstacleMap,
                new Vector2(segmentStart.x, segmentStart.z),
                new Vector2(segmentGoal.x, segmentGoal.z),
                isFirstSegment,
                isLastSegment,
                isFirstSegment,
                carCollider
            );

            List<Vector3> segmentPath = pathPlanner.AStarRun();


            if (segmentPath == null || segmentPath.Count == 0)
            {
                Debug.LogError("No A* path from waypoint " + i + " to " + (i + 1));
                continue;
            }

            //segmentPath = CreateSmoothedPathKeepEndpoints(segmentPath);

            // Avoid duplicate point where two segments touch
            if (fullPath.Count > 0)
            {
                segmentPath.RemoveAt(0);
            }

            fullPath.AddRange(segmentPath);

            // one checkpoint per gate, instead of both infront and after the gate
            bool endedAtAfterGate = (i + 1) % 2 == 0;

            if (endedAtAfterGate)
            {
                gatePathIndices.Add(fullPath.Count - 1);
            }
        }

        if (fullPath.Count > 5 && fullPath.Count < 10)
        {
            breaking_distance = 0.99f;
            next_taget_index = 12f;
            k_p = 1.4f;
            k_d = 0.1f;
        }
        else if (fullPath.Count > 12 && fullPath.Count < 16)
        {
            k_d = 0.1f;
        }
        else if (fullPath.Count > 18 && fullPath.Count < 25)
        {
            k_d = 0.7f;
        }


        for (int i = 0; i < fullPath.Count - 1; i++)
        {
            Debug.DrawLine(
                mapManager.grid.LocalToWorld(fullPath[i]),
                mapManager.grid.LocalToWorld(fullPath[i + 1]),
                Color.blue,
                1000f
            );
        }

        targetIndex = 0;
        targetPos = mapManager.grid.LocalToWorld(fullPath[0]);
        Old_targetPos = targetPos;

    }
    private List<Vector3> CreateSmoothedPathKeepEndpoints(List<Vector3> originalPath)
    {
        if (originalPath == null || originalPath.Count < 4)
        {
            return originalPath;
        }

        List<Vector3> smoothedPath = CreateSmoothedPath(originalPath);

        if (smoothedPath.Count == 0)
        {
            return originalPath;
        }

        smoothedPath[0] = originalPath[0];
        smoothedPath[smoothedPath.Count - 1] = originalPath[originalPath.Count - 1];

        return smoothedPath;
    }
    List<Vector3> CreateSmoothedPath(List<Vector3> originalPath)
    {
        List<Vector3> smoothedPath = new List<Vector3>();

        // Assuming each segment consists of 4 points from the original path
        for (int i = 0; i < originalPath.Count - 3; i += 3)
        {
            Vector3 p0 = originalPath[i];
            Vector3 p1 = originalPath[i + 1];
            Vector3 p2 = originalPath[i + 2];
            Vector3 p3 = originalPath[i + 3];

            // Sample points from the Bezier curve
            for (float t = 0; t <= 1; t += 0.05f) // Adjust the 0.05f for more or fewer points
            {
                Vector3 point = CalculateCubicBezierPoint(t, p0, p1, p2, p3);
                smoothedPath.Add(point);
            }
        }

        return smoothedPath;
    }
    Vector3 CalculateCubicBezierPoint(float t, Vector3 p0, Vector3 p1, Vector3 p2, Vector3 p3)
    {
        float u = 1 - t;
        float tt = t * t;
        float uu = u * u;
        float uuu = uu * u;
        float ttt = tt * t;

        Vector3 point = uuu * p0; // first term
        point += 3 * uu * t * p1; // second term
        point += 3 * u * tt * p2; // third term
        point += ttt * p3; // fourth term

        return point;
    }
    float RemainingPathDistanceToIndex(int fromIndex, int gatePathIndex)
    {
        if (fromIndex >= gatePathIndex)
        {
            return 0f;
        }
        float distance = Vector3.Distance(
            transform.position,
            mapManager.grid.LocalToWorld(fullPath[fromIndex])
        );

        for (int i = fromIndex; i < gatePathIndex && i < fullPath.Count - 1; i++)
        {
            distance += Vector3.Distance(
                mapManager.grid.LocalToWorld(fullPath[i]),
                mapManager.grid.LocalToWorld(fullPath[i + 1])
            );
        }

        return distance;
    }
    public bool HasPassedGate(int gateIndex)
    {
        return gateIndex < gatePathIndices.Count &&
               targetIndex >= gatePathIndices[gateIndex];
    }
    private int GateStartPathIndex(int gateIndex)
    {
        if (gateIndex == 0)
        {
            return 0;
        }

        return gatePathIndices[gateIndex - 1];
    }

    private float PathDistanceBetweenIndices(int startIndex, int endIndex)
    {
        float distance = 0f;

        for (int i = startIndex; i < endIndex && i < fullPath.Count - 1; i++)
        {
            distance += Vector3.Distance(
                mapManager.grid.LocalToWorld(fullPath[i]),
                mapManager.grid.LocalToWorld(fullPath[i + 1])
            );
        }

        return distance;
    }

    public float RemainingPercentToGate(int gateIndex)
    {
        if (gateIndex >= gatePathIndices.Count)
        {
            return 0f;
        }

        int startIndex = GateStartPathIndex(gateIndex);
        int endIndex = gatePathIndices[gateIndex];

        float totalDistance = PathDistanceBetweenIndices(startIndex, endIndex);

        if (totalDistance <= 0.001f)
        {
            return 0f;
        }

        float remainingDistance = RemainingPathDistanceToIndex(targetIndex, endIndex);

        return Mathf.Clamp01(remainingDistance / totalDistance);
    }


    public float RemainingDistanceToGate(int gateIndex)
    {
        if (gateIndex >= gatePathIndices.Count)
        {
            return 0f;
        }

        return RemainingPathDistanceToIndex(targetIndex, gatePathIndices[gateIndex]);
    }
    private bool AllCarsPassedGate(int gateIndex)
    {
        foreach (GameObject car in m_OtherCars)
        {
            AIP3FormationCar ai = car.GetComponent<AIP3FormationCar>();

            if (!ai.HasPassedGate(gateIndex))
            {
                return false;
            }
        }

        return true;
    }


    private void FixedUpdate()
    {
        if (currentGateIndex < gatePathIndices.Count)
        {
            hasPassedCurrentGate = HasPassedGate(currentGateIndex);

            if (AllCarsPassedGate(currentGateIndex))
            {
                currentGateIndex++;
                hasPassedCurrentGate = false;
            }
        }


        float myRemainingPercent = RemainingPercentToGate(currentGateIndex);
        float maxRemainingPercent = myRemainingPercent;

        foreach (GameObject car in m_OtherCars)
        {
            AIP3FormationCar ai = car.GetComponent<AIP3FormationCar>();
            maxRemainingPercent = Mathf.Max(
                maxRemainingPercent,
                ai.RemainingPercentToGate(currentGateIndex)
            );
        }

        // adjust how how of the distance in percentage that we consider em as being ahead
        // 1% (0.01) not good
        bool iAmAhead = myRemainingPercent < maxRemainingPercent - 0.07f;
        Vector3 carPos_World = transform.position;
        float forwardSpeed = Vector3.Dot(my_rigidbody.velocity, transform.forward);

        // speedLogTimer += Time.fixedDeltaTime;
        // if (speedLogTimer >= 0.5f)
        // {
        //     Debug.Log("Forward speed m/s: " + forwardSpeed +
        //               " | km/h: " + (forwardSpeed * 3.6f));
        //     speedLogTimer = 0f;
        // }

        Vector3 target_position1 = mapManager.grid.LocalToWorld(fullPath[targetIndex]);

        if (Vector3.Distance(carPos_World, target_position1) < next_taget_index)
        {
            if (targetIndex < fullPath.Count - 1)
            {
                targetIndex += 1;
                Old_targetPos = targetPos;
            }
        }

        Vector3 targetPos_local = fullPath[targetIndex];
        targetPos = mapManager.grid.LocalToWorld(targetPos_local);
        //Debug.DrawLine(carPos_World, targetPos, Color.yellow);

        Vector3 targetVelocity = 0.05f * (targetPos - Old_targetPos) / Time.fixedDeltaTime;

        Vector3 position_error = (targetPos - carPos_World) * 0.1f;
        Vector3 velocity_error = (targetVelocity - my_rigidbody.velocity) * 0.1f;

        Vector3 desired_acceleration = k_p * position_error + k_d * velocity_error;

        float steering = Vector3.Dot(desired_acceleration, transform.right);
        float acceleration = Vector3.Dot(desired_acceleration, transform.forward);
        acceleration = Mathf.Clamp(acceleration, -1f, 1f);

        steering = Mathf.Clamp(steering, -1f, 1f);

        Debug.DrawLine(targetPos, targetPos + targetVelocity, Color.red);
        //Debug.DrawLine(transform.position, transform.position + my_rigidbody.velocity, Color.blue);
        //Debug.DrawLine(transform.position, transform.position + desired_acceleration, Color.black);

        // prevent gate skip
        bool iPassedCurrentFormationGate = currentGateIndex < gatePathIndices.Count && HasPassedGate(currentGateIndex);

        bool allPassedCurrentFormationGate =
            currentGateIndex < gatePathIndices.Count &&
            AllCarsPassedGate(currentGateIndex);

        bool shouldStopAtGate =
            iPassedCurrentFormationGate &&
            !allPassedCurrentFormationGate;
        // emergency stop, if any car happens to be aiming at the next gate set
        if (iPassedCurrentFormationGate)
        {   Debug.Log("SOS brake");
            acceleration = 0f;
        }
        if (shouldStopAtGate)
        {
            Vector3 p = transform.position + Vector3.up * 3f;
            float s = 2f;

            Debug.DrawLine(p - transform.right * s, p + transform.right * s, Color.red);
            Debug.DrawLine(p - transform.forward * s, p + transform.forward * s, Color.red);

            m_Car.Move(steering, 0f, -1f, 0f);
            return;
        }

        if (iAmAhead)
        {
            Vector3 p = transform.position + Vector3.up * 3f;
            float s = 2f;

            Debug.DrawLine(p - transform.right * s, p + transform.right * s, Color.magenta);
            Debug.DrawLine(p - transform.forward * s, p + transform.forward * s, Color.magenta);
        }
        if (iAmAhead && acceleration > 0f)
        {
            acceleration = -0.8f;
        }
        // final distance reached
        if (targetIndex > fullPath.Count - 2)
        {
            Debug.Log("arrived");
            m_Car.Move(steering, 0f, -1f, 0f);
        }
        else
        {
            float Velo_direction = Vector3.Dot(my_rigidbody.velocity.normalized, transform.forward);
            // adjust these
            if (Vector3.Dot(transform.forward, my_rigidbody.velocity) > 15f)
            {
                acceleration *= -0.1f;
                float handbrake = 0f;

                if (Vector3.Dot(transform.forward, my_rigidbody.velocity) > 30f)
                {
                    handbrake = 1f;
                }
                else if (Vector3.Dot(transform.forward, my_rigidbody.velocity) > 20f)
                {
                    handbrake = 0.5f;
                }
                m_Car.Move(steering, acceleration, acceleration, handbrake);
            }
            else
            {
                // car moving backward, PD wants backward acc
                if (acceleration < 0 && Velo_direction < 0)
                {
                    m_Car.Move(-steering, 0, acceleration, 0f);
                }
                // car moving backward, PD wants forward acc
                else if (acceleration > 0 && Velo_direction < 0)
                {
                    m_Car.Move(-steering, acceleration, 0, 0);
                }
                // normal case
                else
                {
                    m_Car.Move(steering, acceleration, 0, 0f);
                }

            }
        }

        // Temporary idle command while path planning is being rebuilt.
        //m_Car.Move(0f, 0f, 0f, 0f);
    }



}
