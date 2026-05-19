using System.Collections.Generic;
using UnityEngine;
using Imported.StandardAssets.Vehicles.Car.Scripts;
using Scripts.Map;
using Scripts.Game;
using System.Linq;
using Unity.Profiling;


[RequireComponent(typeof(CarController))]
public class AIP3FormationCar : MonoBehaviour
{
    private CarController m_Car; // the car controller we want to use
    private GameObject[] m_OtherCars;
    [Header("Information about car")]
    private int carNumber;
    [HideInInspector] public GameObject my_target;
    private MapManager mapManager;
    public Vector3 target_velocity;
    Vector3 old_target_pos;

    private RaycastHit sphereCastHit;
    private bool didSphereCastHit = false;
    private float sphereCastRadius = 3f;
    private float sphereCastDistance = 5f;

    [Header("Controller")]
    [SerializeField]
    Rigidbody my_rigidbody;
    List<Node> masterPath = new List<Node>();
    private List<Node> my_path;
    private int pathIndex = 0;
    private int my_pathIndex = 0;
    List<Node> classNodes;
    public bool hasPassedCurrentGate = false;

    [Header("Pathfinding")]
    [SerializeField]
    bool debug = true;


    private float inflation = 3.3f;

    float circleRadius = 9f;

    private float maxNodeDistance = 250f;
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

    {   // get the car controller and rigidbody
        m_Car = GetComponent<CarController>();
        my_rigidbody = GetComponent<Rigidbody>();

        // get the obstacle map
        ObstacleMapManager m_ObstacleMapManager = FindObjectOfType<ObstacleMapManager>();
        ObstacleMap obstacleMap = m_ObstacleMapManager.ObstacleMap;

        // update list of cars
        m_OtherCars = GameObject.FindGameObjectsWithTag("Player");

        // create the sphere primitive target
        my_target = GameObject.CreatePrimitive(PrimitiveType.Sphere);
        my_target.GetComponent<Renderer>().enabled = debug;
        SphereCollider sc = my_target.GetComponent<SphereCollider>();
        sc.enabled = false;
        old_target_pos = my_target.transform.position;

        // find the index of this car
        for (int i = 0; i < m_OtherCars.Length; i++)
        {
            if (m_Car == m_OtherCars[i].GetComponent<CarController>())
            {
                carNumber = i;
            }
        }

        // get the leader car
        leader = m_OtherCars[leaderNumber].GetComponent<CarController>();

        //  the list of gate groups and individual gates
        var gateGroups = GameObject.FindGameObjectsWithTag("Target").ToList();
        gateGroups.Reverse();

        Vector3 startPosition = transform.position;
        Vector3 previousPosition = startPosition;
        // Determine the gate number based on the car number (i)
        int gateNumber = GetGateNumberForCar(carNumber);


        // create and store inflated box colliders around obstacles
        List<BoxCollider> bcList = new List<BoxCollider>();

        // create visibility graph nodes:
        List<GameObject> nodes = new List<GameObject>();
        Dictionary<BoxCollider, bool> colliderInflationStatus = new Dictionary<BoxCollider, bool>();

        // Loop through all gate groups to create the master path list
        for (int j = 0; j < gateGroups.Count; j++)
        {
            // make sure we dont look at start or goal
            foreach (GameObject go in obstacleMap.obstacleObjects) if (!go.name.Equals("startSquare") && !go.name.Contains("targetGate"))
                {
                    BoxCollider bc = go.GetComponent<BoxCollider>();

                    if (bc == null)
                    {
                        bc = go.AddComponent<BoxCollider>();
                        colliderInflationStatus[bc] = false;
                    }
                    else
                    {
                        if (!colliderInflationStatus.ContainsKey(bc))
                        {
                            // If the collider exists but is not in the dictionary (edge case)
                            colliderInflationStatus[bc] = false;
                        }
                        bc.enabled = true;
                    }
                    float sizeBasedInflation = 0f;
                    if (!colliderInflationStatus[bc]) // If not inflated yet
                    {
                        if (go.name.Equals("block"))
                        {
                            bc.size = new Vector3(bc.size.x * 0.85f, 1, bc.size.z * 0.85f);
                        }
                        // Adjust inflation based on the size (lossyScale.x) of the GameObject

                        if (go.transform.lossyScale.x <= 15 && go.transform.lossyScale.z <= 15) // Small blocks
                        {
                            // Apply less inflation for small blocks
                            sizeBasedInflation = inflation / (go.transform.lossyScale.x * 1.7f);
                        }
                        else // Larger blocks
                        {
                            // Apply normal inflation for larger blocks
                            sizeBasedInflation = inflation / go.transform.lossyScale.x;
                        }
                        colliderInflationStatus[bc] = true;
                    }


                    bc.size += new Vector3(sizeBasedInflation, 0, sizeBasedInflation);
                    bcList.Add(bc);
                }
            // visibility graph nodes
            classNodes = new List<Node>();
            float y = 1f;

            // get this gate group
            GameObject gateGroup = gateGroups[j];
            gatePosition = gateGroup.transform.GetChild(gateNumber).position;
            GameObject gate = gateGroup.transform.GetChild(gateNumber).gameObject;

            // add gate to list for distance/formation checking during path execution
            gates.Add(gate);


            Vector3 gateForward = gateGroup.transform.GetChild(gateNumber).forward;
            float gateWidth = 8.0f; // Example width or determine dynamically if possible

            // Calculate right vector relative to gate's forward direction
            Vector3 gateRight = Quaternion.Euler(0, 90, 0) * gateForward;
            Vector3 off_set = gateRight * (gateWidth / 2);

            // Adjust nextGate position by offset
            Vector3 nextGate = gatePosition - off_set;


            // add the start node at transform
            GameObject startNodeObject = GameObject.CreatePrimitive(PrimitiveType.Cube);
            startNodeObject.GetComponent<Renderer>().enabled = debug;
            Vector3 startNodePos = previousPosition;
            startNodePos.y = y;
            startNodeObject.transform.position = startNodePos;
            startNodeObject.layer = 2;
            nodes.Add(startNodeObject);

            // add the end node at target
            GameObject endNodeObject = GameObject.CreatePrimitive(PrimitiveType.Cube);
            endNodeObject.GetComponent<Renderer>().enabled = debug;
            Vector3 endNodePos = nextGate;
            endNodePos.y = y;
            endNodeObject.transform.position = endNodePos;
            endNodeObject.layer = 2;
            nodes.Add(endNodeObject);

            // add to list, clamp angle of start to between -pi, +pi
            classNodes.Add(new Node(startNodePos, endNodePos, clampRot((m_Car.transform.eulerAngles.y + 90) / 180 * Mathf.PI)));
            classNodes.Add(new Node(endNodePos, endNodePos, clampRot((m_Car.transform.eulerAngles.y + 90) / 180 * Mathf.PI)));

            // add nodes at corners of objects
            foreach (GameObject go in obstacleMap.obstacleObjects) if (!go.name.Equals("startSquare") && !go.name.Contains("targetGate"))
                {
                    // get this box collider and parent properties
                    BoxCollider bc = go.GetComponent<BoxCollider>();
                    Vector3 parentScale = go.transform.parent.transform.lossyScale;
                    Vector3 scale = go.transform.lossyScale;
                    Vector3 center = Vector3.Scale(go.transform.localPosition, parentScale);  // ...sition + bc.center, sca... but bc.center seems to be tiny all the time
                    center.y = y;

                    // Margin for making sure the edges can go around objects
                    Vector3 margin = new Vector3(0.5f, 0f, 0.5f);
                    Vector3 min = center - Vector3.Scale(bc.size / 2, scale) - margin;
                    min.y = y;
                    Vector3 max = center + Vector3.Scale(bc.size / 2, scale) + margin;
                    max.y = y;

                    // store all corners
                    List<Vector3> corners = new List<Vector3>();
                    corners.Add(min);
                    corners.Add(new Vector3(min.x, min.y, max.z));
                    corners.Add(max);
                    corners.Add(new Vector3(max.x, min.y, min.z));

                    // Temporarily make sure this game object isn't considered for the raycast
                    go.layer = 2;
                    // Raycast from each corner to their corresponding center and keep all nodes that didn't intersect with any other objects
                    foreach (Vector3 corner in corners)
                    {
                        // Make sure no nodes are inside any boxcollider
                        bool noCorner = false;
                        foreach (BoxCollider bColl in bcList) if (bColl != bc)
                            {
                                if (Vector3.Magnitude(bColl.ClosestPoint(corner) - corner) <= 2 * Vector3.Magnitude(margin))
                                {
                                    noCorner = true;
                                    break;
                                }
                            }
                        // if no nodes inside this box collider, can add one at the corner
                        if (!noCorner)
                        {
                            GameObject node = GameObject.CreatePrimitive(PrimitiveType.Cube);
                            node.GetComponent<Renderer>().enabled = debug;
                            node.transform.position = corner;
                            node.layer = 2;
                            nodes.Add(node);
                            classNodes.Add(new Node(corner, endNodePos));
                        }
                    }
                    // reset layer
                    go.layer = 0;
                }


            // Create visibility graph edges:
            float maxDist = maxNodeDistance;
            foreach (Node node in classNodes)
            {
                // this node has now been checked, check close nodes if they havent already been
                node.isChecked = true;
                Vector3 pos = node.position;
                foreach (Node otherNode in classNodes) if (!otherNode.isChecked && Vector3.Distance(pos, otherNode.position) <= maxDist)
                    {
                        Vector3 otherPos = otherNode.position;
                        // get raycast from this node to the other node, see if we encounter anything
                        RaycastHit hitInfo;
                        LayerMask mask = LayerMask.GetMask("Ignore Raycast");
                        bool raycastBool = Physics.Raycast(pos, otherPos - pos, out hitInfo, Vector3.Distance(pos, otherPos), ~mask);

                        // if no, add this as a neighbour
                        if (!raycastBool)
                        {

                            node.neighbors.Add(otherNode);
                            otherNode.neighbors.Add(node);

                            // create edge and line renderer for debugging
                            GameObject edge = new GameObject();

                            // filter out unused visibility edges
                            if (!debug)
                            {
                                LineRenderer lr = edge.AddComponent<LineRenderer>();
                                lr.widthMultiplier = 2f;
                                lr.SetPosition(0, node.position);
                                lr.SetPosition(1, otherNode.position);
                            }
                        }
                    }
            }

            // A*
            my_path = AStar(classNodes, 0, 1);

            // draw edges in the path
            Node prevN = my_path[0];
            foreach (Node n in my_path)
            {
                GameObject pathEdge = new GameObject();

                LineRenderer lr = pathEdge.AddComponent<LineRenderer>();
                lr.widthMultiplier = 1f;
                lr.SetPosition(0, prevN.position);
                lr.SetPosition(1, n.position);

                prevN = n;
            }

            // check if the path between two nodes has a sharp turn angle
            foreach (Node n in my_path) if (n.parent != null)
                {
                    if (Mathf.Abs(n.angle - n.parent.angle) > Mathf.PI / 8)
                    {
                        n.parent.isTightCorner = true;
                    }
                }

            // check every node that comes from a sharp turn
            // essentially pushes nodes out by inflating around a circle
            for (int i = 1; i < my_path.Count - 1; i++) if (my_path[i].isTightCorner)
                {
                    // if (next path node is within distance(circleRadius), make them into one circle.)
                    GameObject circle = GameObject.CreatePrimitive(PrimitiveType.Sphere);
                    circle.GetComponent<Renderer>().enabled = debug;
                    Vector3 nextDir = new Vector3(-Mathf.Cos(my_path[i].angle), 0, -Mathf.Sin(my_path[i].angle));
                    Vector3 prevDir = new Vector3(Mathf.Cos(my_path[i + 1].angle), 0, Mathf.Sin(my_path[i + 1].angle));
                    Vector3 orthNextDir = new Vector3(-Mathf.Cos(my_path[i].angle + Mathf.PI / 2), 0, -Mathf.Sin(my_path[i].angle + Mathf.PI / 2));
                    orthNextDir *= Mathf.Sign(Vector3.Dot(prevDir, orthNextDir));
                    Vector3 orthPrevDir = new Vector3(Mathf.Cos(my_path[i + 1].angle + Mathf.PI / 2), 0, Mathf.Sin(my_path[i + 1].angle + Mathf.PI / 2));
                    orthPrevDir *= Mathf.Sign(Vector3.Dot(nextDir, orthPrevDir));

                    Vector3 bisector = Vector3.Normalize(nextDir + prevDir);
                    Vector3 center = my_path[i].position;
                    float offset = circleRadius / Mathf.Abs(Mathf.Sin((my_path[i + 1].angle - (my_path[i].angle - Mathf.PI)) / 2));
                    center += bisector * (offset);

                    circle.transform.position = center;
                    circle.transform.localScale = new Vector3(circleRadius * 2, 0.01f, circleRadius * 2);
                    circle.GetComponent<SphereCollider>().enabled = false;   //    <------------- this one was debug

                    List<Node> circleNodes = new List<Node>();
                    float thMax = 2 * Mathf.Acos(circleRadius / offset);
                    thMax *= -Mathf.Sign(Mathf.Sin(my_path[i].angle - my_path[i + 1].angle)); // Sin??? huh??? Accidentally got it to work

                    int nNodes = 15;
                    nNodes--;
                    GameObject temp = new GameObject();
                    temp.transform.SetParent(circle.transform);
                    temp.transform.localPosition = -orthPrevDir / 2;
                    for (int k = 0; k < nNodes + 1; k++)
                    {
                        circleNodes.Add(new Node(temp.transform.position, endNodePos));
                        circleNodes[k].isTightCorner = true;
                        circle.transform.eulerAngles += new Vector3(0, thMax * 180 / Mathf.PI / nNodes, 0);
                    }

                    foreach (Node n in circleNodes)
                    {
                        GameObject no = GameObject.CreatePrimitive(PrimitiveType.Cube);
                        no.GetComponent<Renderer>().enabled = debug;
                        no.transform.position = n.position;
                        BoxCollider bc = no.GetComponent<BoxCollider>();
                        bc.enabled = false;
                    }
                    circleNodes.Reverse();
                    my_path.RemoveAt(i);
                    my_path.InsertRange(i, circleNodes);
                    i += nNodes;
                }

            for (int i = 1; i < my_path.Count; i++)
            {
                my_path[i].setParent(my_path[i - 1]);
            }

            for (int i = 1; i < my_path.Count - 1; i++)
            {
                if (!my_path[i].objectIsPast(my_path[i + 1].position))
                {
                    my_path.RemoveAt(i);
                    i--;
                }
            }

            // display angle and stuffs around nodes, keep it for now
            /*foreach (Node n in classNodes)
            {
                GameObject nodeee = new GameObject();
                nodeee.transform.position = n.position;
                nodeee.transform.localScale = new Vector3(3, 3, 3);
                TextMesh tm = nodeee.AddComponent<TextMesh>();
                tm.text = n.angle.ToString("#.#");
            }*/

            my_pathIndex++;

            // Add the current path to the master path list
            masterPath.AddRange(my_path);
            my_target.transform.position = masterPath[0].position;
            previousPosition = nextGate;
        }

        // Disable inflated box colliders
        foreach (GameObject go in obstacleMap.obstacleObjects) if (!go.name.Equals("startSquare") && !go.name.Contains("targetGate"))
            {
                BoxCollider bc = go.GetComponent<BoxCollider>();
                bc.enabled = false;
            }
        // Disable collision of nodes
        foreach (GameObject node in nodes)
        {
            BoxCollider bc = node.GetComponent<BoxCollider>();
            bc.enabled = false;
        }
    }

    private void FixedUpdate()
    {
        bool allCarsPassed = true;
        foreach (Node n in masterPath)
        {
            Debug.DrawLine(n.position, n.position + new Vector3(Mathf.Cos(n.angle), 0, Mathf.Sin(n.angle)) * 3);
        }

        float maxMoveDistance = 0.06f;

        Vector3 carPos2D = transform.position;
        carPos2D.y = my_target.transform.position.y;
        maxMoveDistance += Mathf.Max(0f, 2f - Vector3.Distance(my_target.transform.position, carPos2D)) / 2;

        if (Vector3.Dot(Vector3.Normalize(carPos2D - my_target.transform.position), new Vector3(Mathf.Cos(masterPath[pathIndex].angle), 0, Mathf.Sin(masterPath[pathIndex].angle))) > -0.5)
        {
            maxMoveDistance += 0.45f;
        }

        // update the targets position, moving by a maximum of maxMoveDistance
        my_target.transform.position = Vector3.MoveTowards(my_target.transform.position, masterPath[pathIndex].position, maxMoveDistance);

        if (pathIndex < masterPath.Count - 1)
        {
            if (Vector3.Distance(my_target.transform.position, masterPath[pathIndex].position) < 0.1f)
            {
                pathIndex++;
            }
            /*if (masterPath[pathIndex].objectIsPast(carPos2D))
            {
                int i = 1;
                while (!masterPath[pathIndex].objectIsPast(masterPath[pathIndex + i].position))
                {
                    i++;
                }
                pathIndex += i;
            }*/
        }


        // get the current target position and velocity
        Vector3 target_position = my_target.transform.position;
        target_velocity = (target_position - old_target_pos) / Time.fixedDeltaTime;
        old_target_pos = target_position;

        // make sure target velocity is not above max speed
        if (target_velocity.magnitude > maxSpeed)
        {
            target_velocity *= maxSpeed / target_velocity.magnitude;
        }

        // a PD-controller to get desired acceleration from errors in position and velocity
        Vector3 position_error = target_position - transform.position;
        Vector3 velocity_error = target_velocity - my_rigidbody.velocity;
        Vector3 desired_acceleration = k_p * position_error + k_d * velocity_error;

        float steering = Vector3.Dot(desired_acceleration, transform.right);
        float acceleration = Vector3.Dot(desired_acceleration, transform.forward);

        Debug.DrawLine(target_position, target_position + target_velocity, Color.red);
        Debug.DrawLine(transform.position, transform.position + my_rigidbody.velocity, Color.blue);
        Debug.DrawLine(transform.position, transform.position + desired_acceleration, Color.black);


        // looking at up to 5 steps ahead, controll speed at sharp turns
        for (int i = 0; i < 5; i++)
        {
            if (pathIndex + i < masterPath.Count)
            {
                if (masterPath[pathIndex + i].isTightCorner)
                {
                    if (Vector3.Distance(my_target.transform.position, masterPath[pathIndex + i].position) < Vector3.Magnitude(my_rigidbody.velocity) * 2f)
                    {
                        if (Vector3.Magnitude(my_rigidbody.velocity) > 10)
                        {
                            acceleration = -0.8f;
                        }
                    }
                    break;
                }
            }
        }

        // formation checking by comparing distances to gate between cars
        if (currentGateIndex < gates.Count)
        {
            GameObject currentTargetGate = gates[currentGateIndex];
            Vector3 gatePosition = currentTargetGate.transform.position;
            Vector3 gateForward = currentTargetGate.transform.forward;

            foreach (GameObject car in m_OtherCars)
            {

                if (!HasPassedGate(gatePosition, gateForward, car.transform.position))
                {
                    allCarsPassed = false;
                    // break;
                }

            }
            bool anyCarSignificantlyBehind = false;
            bool allCarsAreAhead = true;
            if (allCarsPassed)
            {
                currentGateIndex++;
            }
            else
            {
                if (HasPassedGate(gatePosition, gateForward, transform.position))
                {
                    acceleration *= 0.001f;
                }
            }

            float Distancefromcartogate = DistanceToGate(transform.position);
            float Distancefromleadertogate = leader.GetComponent<AIP3FormationCar>().DistanceToGate(leader.transform.position);

            // if the car is ahead of the leader
            if (Distancefromcartogate + 1 < Distancefromleadertogate)
            {
                acceleration *= Mathf.Clamp01(0.8f / Mathf.Abs(Distancefromleadertogate - Distancefromcartogate));
            }


            foreach (GameObject otherCar in m_OtherCars)
            {
                if (otherCar != leader.gameObject)
                {
                    AIP3FormationCar carScript = otherCar.GetComponent<AIP3FormationCar>();
                    float distanceFromOtherCarToGate = carScript.DistanceToGate(otherCar.transform.position);

                    // Check if any car is behind
                    if (distanceFromOtherCarToGate > Distancefromleadertogate + 1)
                    {
                        anyCarSignificantlyBehind = true;
                        allCarsAreAhead = false;
                        // break;
                    }
                }
            }
            if (anyCarSignificantlyBehind)
            {
                leader.GetComponent<AIP3FormationCar>().shouldMove = false; // Encourage leader to slow down for others
            }
            if (allCarsAreAhead)
            {
                leader.GetComponent<AIP3FormationCar>().shouldMove = true; // All cars are ahead
            }
            if (!shouldMove)
            {
                acceleration *= 0.2f;
            }
        }
        m_Car.Move(steering, acceleration, acceleration, 0f);
    }

    // --- PATHFINDING ---
    #region
    private List<Node> AStar(List<Node> nodes, int startIdx, int endIdx)
    {
        // Start pos
        Node startNode = nodes[startIdx];
        Node goalNode = nodes[endIdx];
        List<Node> openList = new List<Node>();
        HashSet<Node> closedList = new HashSet<Node>();
        openList.Add(startNode);

        while (openList.Count > 0)
        {
            openList.Sort((node1, node2) => node1.fCost.CompareTo(node2.fCost));
            Node currNode = openList[0];
            closedList.Add(currNode);
            openList.Remove(currNode);
            if (currNode == goalNode)
            {
                // Debug.Log("Goal!!");
                foreach (Node n in closedList)
                {
                    GameObject closedNode = GameObject.CreatePrimitive(PrimitiveType.Cube);
                    closedNode.GetComponent<Renderer>().enabled = debug;
                    closedNode.transform.position = n.position;
                    closedNode.layer = 2;
                    closedNode.transform.localScale = new Vector3(2, 2, 2);
                    BoxCollider bc = closedNode.GetComponent<BoxCollider>();
                    bc.enabled = false;
                }

                return RetracePath(startNode, goalNode);
            }

            foreach (Node neighbor in currNode.neighbors) if (!closedList.Contains(neighbor))
                {
                    if (!openList.Contains(neighbor))
                    {
                        neighbor.setParent(currNode);
                        neighbor.updateCost();
                        openList.Add(neighbor);
                    }
                    else
                    {
                        float newCost = currNode.gCost + neighbor.testCost(currNode, goalNode.position);
                        if (newCost < neighbor.fCost || (newCost == neighbor.fCost && currNode.hCost < neighbor.hCost))
                        {
                            neighbor.setParent(currNode);
                            neighbor.updateCost();
                        }
                    }
                }
        }
        return null;
    }

    // check if the current nodes angle is moving along the vector between it and the next node
    private bool isForward(Node curr, Node next)
    {
        Vector3 dir = new Vector3(Mathf.Cos(curr.angle), 0, Mathf.Sin(curr.angle));
        return Vector3.Dot(dir, next.position - curr.position) >= 0;
    }

    // retrace path all the way back to top from endNode, then reverse it
    private List<Node> RetracePath(Node startNode, Node endNode)
    {
        List<Node> path = new List<Node>();
        Node currNode = endNode;

        while (currNode != startNode)
        {
            path.Add(currNode);
            currNode = currNode.parent;
        }
        path.Add(currNode);
        path.Reverse();
        return path;
    }

    // keeps values between -pi, +pi
    public float clampRot(float radians)
    {
        return ((radians + Mathf.PI) % (2 * Mathf.PI)) - Mathf.PI;
    }
    #endregion

    // --- FORMATION ---
    #region
    // each car corresponds to a particular gate
    private int GetGateNumberForCar(int carNumber)
    {
        int gateNumber = -1; // Default to an invalid number in case carNumber is not matched
        switch (carNumber)
        {
            case 0: gateNumber = 2; break;
            case 1: gateNumber = 4; break;
            case 2: gateNumber = 0; break;
            case 3: gateNumber = 3; break;
            case 4: gateNumber = 1; break;
            default: break;
        }
        return gateNumber;
    }

    // calucalte distances to gates for formation checking, with some offset adjustment
    public float DistanceToGate(Vector3 carPosition)
    {
        if (currentGateIndex < gates.Count)
        {
            Vector3 gatePosition = gates[currentGateIndex].transform.position;
            Vector3 gateforward = gates[currentGateIndex].transform.forward;
            float gateWidth = 8.0f;
            Vector3 gateRight = Quaternion.Euler(0, 90, 0) * gateforward;
            Vector3 off_set = gateRight * (gateWidth / 2);
            Vector3 gateposition_adj = gatePosition - off_set;
            Debug.DrawLine(gateposition_adj, carPosition, Color.green, duration: 1f);
            return Vector3.Distance(carPosition, gateposition_adj);
        }
        return 10f;
    }

    // check if a car has pass a gate
    bool HasPassedGate(Vector3 gatePosition, Vector3 gateForward, Vector3 carPosition)
    {
        Vector3 fromGateToCar = carPosition - gatePosition;
        float forwardDistanceFromGate = Vector3.Dot(fromGateToCar, gateForward);
        return forwardDistanceFromGate > 0;
    }

    // little visualization, sphere in front of the car 
    void OnDrawGizmos()
    {
        Gizmos.color = Color.red;

        if (didSphereCastHit)
        {

            Gizmos.DrawLine(transform.position, sphereCastHit.point);


            Gizmos.DrawWireSphere(sphereCastHit.point, sphereCastRadius);
        }
        else
        {
            Gizmos.DrawLine(transform.position, transform.position + transform.forward * sphereCastDistance);
            Gizmos.DrawWireSphere(transform.position + transform.forward * sphereCastDistance, sphereCastRadius);
        }
    }

    // meant to check distances between cars but not using it currently
    float CalculateDistanceToCarInFront()
    {
        // Cast a sphere forward from the car to detect the car in front
        didSphereCastHit = Physics.SphereCast(transform.position, sphereCastRadius, transform.forward, out sphereCastHit, sphereCastDistance);

        // Check if the hit object is tagged as a car
        if (didSphereCastHit && sphereCastHit.collider.CompareTag("Player"))
        {
            return sphereCastHit.distance;
        }

        return 10;
    }
    #endregion
}