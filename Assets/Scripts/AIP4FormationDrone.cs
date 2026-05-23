using System.Collections.Generic;
using UnityEngine;
using Scripts.Map;
using Scripts.Vehicle;
using System.Linq;

[RequireComponent(typeof(DroneController))]
public class AIP4FormationDrone : MonoBehaviour
{
    private AStar pathPlanner;
    private DroneController m_Drone; // the car controller we want to use
    private GameObject[] m_OtherDrones;
    [Header("Information about drone")]
    private int droneNumber;
    private MapManager mapManager;
    [Header("Controller")]
    [SerializeField]
    Rigidbody my_rigidbody;

    List<Vector3> waypoints = new List<Vector3>();
    public bool hasPassedCurrentGate = false;
    List<Vector3> fullPath = new List<Vector3>();
    private BoxCollider droneCollider;
    float next_taget_index = 8f;
    private Vector3 targetPos;
    private Vector3 Old_targetPos;
    float k_p = 1f;
    float k_d = 1f;
    float breaking_distance = 0.70f;

    [Header("Pathfinding")]
    private VelocityObstacle velocityObstacle;
    private GameObject[] obstacleObjects;
    DroneController leader;

    int leaderNumber = 2; // from left to right 2 4 0 3 1
    private int targetIndex;
    List<int> gatePathIndices = new List<int>();
    private int currentGateIndex = 0;
    public List<Vector3> FullPath => fullPath;
    private List<Vector3> pathConflictPoints = new List<Vector3>();

    private float stuckTimer = 0f;
    private float reverseTimer = 0f;
    private bool useVO;
    private const float stuckSpeedThreshold = 0.25f;
    private const float stuckTimeThreshold = 1.5f;
    private const float reverseDuration = 0.7f;
    private Vector3 brake;

    private void Start()
    {
        // get the drone controller and rigidbody
        m_Drone = GetComponent<DroneController>();
        my_rigidbody = GetComponent<Rigidbody>();
        droneCollider = transform.GetChild(0).GetChild(1).GetComponent<BoxCollider>();
        //Debug.Log("droneCollider = " + droneCollider);
        mapManager = FindObjectOfType<MapManager>();

        // get the obstacle map
        ObstacleMapManager m_ObstacleMapManager = FindObjectOfType<ObstacleMapManager>();
        ObstacleMap obstacleMap = m_ObstacleMapManager.ObstacleMap;
        obstacleObjects = obstacleMap.obstacleObjects.ToArray();

        velocityObstacle = new VelocityObstacle();
        velocityObstacle.maxSpeed = 20f;
        velocityObstacle.neighbourRadius = 15f;
        velocityObstacle.pathWeight = 0.9f;
        velocityObstacle.agentRadius = 3f;
        velocityObstacle.obstacleRadius = 3f;
        velocityObstacle.timeHorizon = 5f;
        velocityObstacle.availableVelocitiesDebug = true;
        velocityObstacle.candidateFanHalfAngleRadians = 0.5f;

        // update list of drones
        m_OtherDrones = GameObject.FindGameObjectsWithTag("Player").OrderBy(drone => drone.transform.position.x).ToArray();


        for (int i = 0; i < m_OtherDrones.Length; i++)
        {
            if (m_Drone == m_OtherDrones[i].GetComponent<DroneController>())
            {
                droneNumber = i;
            }
            // show car number----------------------------------------------
            GameObject label = new GameObject("DroneNumberLabel");
            label.transform.SetParent(m_OtherDrones[i].transform);
            label.transform.localPosition = new Vector3(0f, 3f, 0f);
            label.transform.localRotation = Quaternion.Euler(90f, 0f, 0f);


            TextMesh text_nr = label.AddComponent<TextMesh>();
            text_nr.text = (i + 1).ToString(); // shows 1, 2, 3...
            text_nr.characterSize = 2.0f;
            text_nr.anchor = TextAnchor.MiddleCenter;
            text_nr.alignment = TextAlignment.Center;
            text_nr.color = Color.blue;
        }

        leader = m_OtherDrones[leaderNumber].GetComponent<DroneController>();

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
        float gateApproachDistance = 1.0f;
        float gateExitDistance = 1.0f;
        // Determine the gate number based on the car number (i)
        foreach (GameObject gateGroup in gateGroups)
        {
            Transform gate = gateGroup.transform.GetChild(droneNumber);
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
                droneCollider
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

        // if (fullPath.Count > 5 && fullPath.Count < 10)
        // {
        //     breaking_distance = 0.99f;
        //     next_taget_index = 12f;
        //     k_p = 1.4f;
        //     k_d = 0.1f;
        // }
        // else if (fullPath.Count > 12 && fullPath.Count < 16)
        // {
        //     k_d = 0.1f;
        // }
        // else if (fullPath.Count > 18 && fullPath.Count < 25)
        // {
        //     k_d = 0.7f;
        // }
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
    private bool AllDronesPassedGate(int gateIndex)
    {
        foreach (GameObject drone in m_OtherDrones)
        {
            AIP4FormationDrone ai = drone.GetComponent<AIP4FormationDrone>();

            if (!ai.HasPassedGate(gateIndex))
            {
                return false;
            }
        }

        return true;
    }
    private bool HandleStuckRecovery(bool shouldStopAtGate)
    {
        if (shouldStopAtGate || targetIndex >= fullPath.Count - 2)
        {
            stuckTimer = 0f;
            reverseTimer = 0f;
            return false;
        }

        if (reverseTimer > 0f)
        {
            reverseTimer -= Time.fixedDeltaTime;

            Vector3 p = transform.position + Vector3.up * 4f;
            float s = 2f;
            Debug.DrawLine(p - transform.right * s, p + transform.right * s, new Color(1f, 0.5f, 0f));
            Debug.DrawLine(p - transform.forward * s, p + transform.forward * s, new Color(1f, 0.5f, 0f));

            Vector3 reverseAcceleration = -transform.forward * 0.5f;
            m_Drone.Move(reverseAcceleration.x, reverseAcceleration.z);
            return true;
        }

        bool barelyMoving = my_rigidbody.velocity.magnitude < stuckSpeedThreshold;
        bool targetNotReached = Vector3.Distance(transform.position, targetPos) > next_taget_index;

        if (barelyMoving && targetNotReached)
        {
            stuckTimer += Time.fixedDeltaTime;
        }
        else
        {
            stuckTimer = 0f;
        }

        if (stuckTimer >= stuckTimeThreshold)
        {
            stuckTimer = 0f;
            reverseTimer = reverseDuration;
            Vector3 reverseAcceleration = -transform.forward * 0.5f;
            m_Drone.Move(reverseAcceleration.x, reverseAcceleration.z);
            return true;
        }

        return false;
    }
    public float RemainingDistanceToCurrentGate()
    {
        if (currentGateIndex >= gatePathIndices.Count)
        {
            return 0f;
        }

        return RemainingPathDistanceToIndex(targetIndex, gatePathIndices[currentGateIndex]);
    }

    private void FixedUpdate()
    {

        Vector3 brake = Vector3.zero;
        Vector3 horizon = new Vector3(transform.right.x, 0, transform.right.z);
        Vector3 vertical = new Vector3(transform.forward.x, 0, transform.forward.z);
        if (currentGateIndex < gatePathIndices.Count)
        {
            hasPassedCurrentGate = HasPassedGate(currentGateIndex);

            if (AllDronesPassedGate(currentGateIndex))
            {
                currentGateIndex++;
                hasPassedCurrentGate = false;
            }
        }
        float myRemainingPercent = RemainingPercentToGate(currentGateIndex);
        float maxRemainingPercent = myRemainingPercent;

        foreach (GameObject drone in m_OtherDrones)
        {
            AIP4FormationDrone ai = drone.GetComponent<AIP4FormationDrone>();
            maxRemainingPercent = Mathf.Max(
                maxRemainingPercent,
                ai.RemainingPercentToGate(currentGateIndex)
            );
        }
        // adjust how how of the distance in percentage that we consider em as being ahead
        bool iAmAhead = myRemainingPercent < maxRemainingPercent - 0.02f;
        Vector3 dronePos_World = transform.position;
        float forwardSpeed = Vector3.Dot(my_rigidbody.velocity, transform.forward);

        // speedLogTimer += Time.fixedDeltaTime;
        // if (speedLogTimer >= 0.5f)
        // {
        //     Debug.Log("Forward speed m/s: " + forwardSpeed +
        //               " | km/h: " + (forwardSpeed * 3.6f));
        //     speedLogTimer = 0f;
        // }

        Vector3 target_position1 = mapManager.grid.LocalToWorld(fullPath[targetIndex]);
        if (Vector3.Distance(dronePos_World, target_position1) < next_taget_index)
        {
            if (targetIndex < fullPath.Count - 1)
            {
                targetIndex += 1;
                Old_targetPos = targetPos;
            }
        }

        Vector3 targetPos_local = fullPath[targetIndex];
        targetPos = mapManager.grid.LocalToWorld(targetPos_local);
        Debug.DrawLine(dronePos_World, targetPos, Color.yellow);

        Vector3 targetVelocity = (targetPos - Old_targetPos) / Time.fixedDeltaTime;

        if (targetVelocity.magnitude > velocityObstacle.maxSpeed)
        {
            targetVelocity = targetVelocity.normalized * velocityObstacle.maxSpeed;
        }

        Vector3 position_error = (targetPos - dronePos_World) * 0.1f;
        Vector3 velocity_error = (targetVelocity - my_rigidbody.velocity) * 0.1f;

        Vector3 desired_acceleration = k_p * position_error + k_d * velocity_error;

        // command.y = 0f;
        // desired_acceleration.y = 0f;
        // brake.y = 0f;

        #region  
        // one leader mechanic
        AIP4FormationDrone leaderAI = leader.GetComponent<AIP4FormationDrone>();

        float myDistance = RemainingDistanceToCurrentGate();
        float leaderDistance = leaderAI.RemainingDistanceToCurrentGate();

        float aheadAmount = leaderDistance - myDistance;

        // if its ahead and moving, breaks
        if (aheadAmount > 1f && my_rigidbody.velocity.magnitude > 0.1f)
        {

            desired_acceleration -= aheadAmount * my_rigidbody.velocity.normalized;
        }
        // if the leader is ahead
        if (m_Drone == leader)
        {
            float maxDistance = myDistance;

            foreach (GameObject drone in m_OtherDrones)
            {
                AIP4FormationDrone ai = drone.GetComponent<AIP4FormationDrone>();
                maxDistance = Mathf.Max(maxDistance, ai.RemainingDistanceToCurrentGate());
            }

            float leaderAheadAmount = maxDistance - myDistance;

            if (leaderAheadAmount > 1f && my_rigidbody.velocity.magnitude > 0.1f)
            {
                desired_acceleration -= leaderAheadAmount * my_rigidbody.velocity.normalized;
            }
        }
        #endregion

        // prevent gate skip
        bool iPassedCurrentFormationGate = currentGateIndex < gatePathIndices.Count && HasPassedGate(currentGateIndex);

        bool allPassedCurrentFormationGate =
            currentGateIndex < gatePathIndices.Count &&
            AllDronesPassedGate(currentGateIndex);

        bool shouldStopAtGate =
            iPassedCurrentFormationGate &&
            !allPassedCurrentFormationGate;

        // emergency stop, if this drone is waiting for the formation at the gate
        if (shouldStopAtGate)
        {
            Vector3 p = transform.position + Vector3.up * 3f;
            float s = 2f;

            Debug.DrawLine(p - transform.right * s, p + transform.right * s, Color.red);
            Debug.DrawLine(p - transform.forward * s, p + transform.forward * s, Color.red);
            desired_acceleration = -my_rigidbody.velocity;

        }
        // not sure if it is needed
        // if (HandleStuckRecovery(shouldStopAtGate))
        // {
        //     return;
        // }
        if (iAmAhead)
        {
            Vector3 p = transform.position + Vector3.up * 3f;
            float s = 2f;

            Debug.DrawLine(p - transform.right * s, p + transform.right * s, Color.magenta);
            Debug.DrawLine(p - transform.forward * s, p + transform.forward * s, Color.magenta);

        }

        #region
        // // slow everyone that is ahead mechanic
        // if (iAmAhead && Vector3.Dot(desired_acceleration, transform.forward) > 0f)
        // {
        //     desired_acceleration = -my_rigidbody.velocity * 0.3f;
        //     // brake = my_rigidbody.velocity;
        //     // brake.y = 0f;
        // }

        #endregion
        // final distance reached
        if (targetIndex > fullPath.Count - 2)
        {
            Debug.Log("arrived");
            desired_acceleration = -my_rigidbody.velocity;
        }
        else
        {
            // just for safety
            // if (Vector3.Dot(transform.forward, my_rigidbody.velocity) > 30f)
            // {
            //     brake = my_rigidbody.velocity / 2;
            // }
        }
        Vector3 command = desired_acceleration - brake;
        command.y = 0f;
        float h = Vector3.Dot(command, horizon);
        float v = Vector3.Dot(command, vertical);
        h = Mathf.Clamp(h, -15f, 15f);
        v = Mathf.Clamp(v, -15f, 15f);
        m_Drone.Move(h, v);

    }
}
