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
    List<Node> masterPath = new List<Node>();
    private List<Node> my_path;
    private int pathIndex = 0;
    private int my_pathIndex = 0;
    List<Vector3> waypoints = new List<Vector3>();
    List<Node> classNodes;
    public bool hasPassedCurrentGate = false;
    List<Vector3> fullPath = new List<Vector3>();
    private BoxCollider carCollider;


    [Header("Pathfinding")]
    [SerializeField]

    CarController leader;
    Vector3 gatePosition;
    [Header("Virtual Structure")]
    int leaderNumber = 2; // from left to right 2 4 0 3 1
    public float k_p = 2f;

    public float k_d = 0.5f;

    private float maxSpeed = 20f; // need a doublecheck
    public bool shouldMove = true;
    private int currentGateIndex = 0;
    private List<GameObject> gates = new List<GameObject>(); // list for distance/formation checking

    private void Start()

    {


        // get the car controller and rigidbody
        m_Car = GetComponent<CarController>();
        my_rigidbody = GetComponent<Rigidbody>();
        carCollider = gameObject.transform
            .Find("Colliders/ColliderBottom")
            .gameObject
            .GetComponent<BoxCollider>();
        Debug.Log("carCollider = " + carCollider);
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
        float gateApproachDistance = 3.0f;
        float gateExitDistance = 3.0f;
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


        // Loop through all gate groups to create the master path list
        for (int j = 0; j < gateGroups.Count; j++)
        {
            // make sure we dont look at start or goal
            foreach (GameObject go in obstacleMap.obstacleObjects) if (!go.name.Equals("startSquare") && !go.name.Contains("targetGate"))
            {

            }


            // get this gate group
            GameObject gateGroup = gateGroups[j];
            gatePosition = gateGroup.transform.GetChild(carNumber).position;
            GameObject gate = gateGroup.transform.GetChild(carNumber).gameObject;

            // add gate to list for distance/formation checking during path execution
            gates.Add(gate);


            Vector3 gateForward = gateGroup.transform.GetChild(carNumber).forward;
            float gateWidth = 8.0f; // Example width or determine dynamically if possible

            // Calculate right vector relative to gate's forward direction
            Vector3 gateRight = Quaternion.Euler(0, 90, 0) * gateForward;
            Vector3 off_set = gateRight * (gateWidth / 2);

            // Adjust nextGate position by offset
            Vector3 nextGate = gatePosition - off_set;

        }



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

    private void FixedUpdate()
    {
        bool allCarsPassed = true;


        // formation checking by comparing distances to gate between cars
        if (currentGateIndex < gates.Count)
        {
            GameObject currentTargetGate = gates[currentGateIndex];
            Vector3 gatePosition = currentTargetGate.transform.position;
            Vector3 gateForward = currentTargetGate.transform.forward;

            foreach (GameObject car in m_OtherCars)
            {


            }

            if (allCarsPassed)
            {

            }
            else
            {

            }



            foreach (GameObject otherCar in m_OtherCars)
            {

            }

        }
        // Temporary idle command while path planning is being rebuilt.
        m_Car.Move(0f, 0f, 0f, 0f);
    }



}
