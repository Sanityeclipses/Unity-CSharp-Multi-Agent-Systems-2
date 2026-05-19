using System.Collections.Generic;
using UnityEngine;
using Scripts.Map;
using Scripts.Vehicle;
using System.Linq;

[RequireComponent(typeof(DroneController))]
public class AIP4FormationDrone : MonoBehaviour
{
    private DroneController m_Drone; // the Drone controller we want to use
    private GameObject[] m_OtherDrones;
    [Header("Information about Drone")]
    private int droneNumber;
    private int gateNumber;
    [HideInInspector] public GameObject my_target;
    private MapManager mapManager;

    float circleRadius = 7f;
    public Vector3 target_velocity;
    Vector3 old_target_pos;


    float maxNodeDistance = 250f;

    Rigidbody my_rigidbody;
    List<Node> masterPath = new List<Node>();
    private List<Node> my_path;
    private int pathIndex = 0;
    private int my_pathIndex = 0;
    List<Node> classNodes;
    DroneController leader;

    [Header("Virtual Structure")]
    public bool shouldMove = true;
    int leaderNumber = 2; // from left to right 2 4 0 3 1
    [Header("Pathfinding")]

    bool debug = true;

    private List<GameObject> gates = new List<GameObject>(); // List to store all gates
    private int currentGateIndex = 0;

    private RaycastHit sphereCastHit;
    private bool didSphereCastHit = false;
    private float sphereCastRadius = 3f;
    private float sphereCastDistance = 5f;
    public bool hasPassedCurrentGate = false;

    float inflation = 3.3f;

    [Header("Controller")]

    public float k_p = 2f;

    public float k_d = 0.5f;

    private float maxSpeed = 15f;

    private void Start()
    {
        m_Drone = GetComponent<DroneController>();

        my_rigidbody = GetComponent<Rigidbody>();
        mapManager = FindObjectOfType<MapManager>();
        var m_ObstacleMapManager = FindObjectOfType<ObstacleMapManager>();
        var obstacleMap = m_ObstacleMapManager.ObstacleMap;
        m_OtherDrones = GameObject.FindGameObjectsWithTag("Player");

        my_target = GameObject.CreatePrimitive(PrimitiveType.Sphere);
        my_target.GetComponent<Renderer>().enabled = debug;
        SphereCollider sc = my_target.GetComponent<SphereCollider>();
        sc.enabled = false;

        old_target_pos = my_target.transform.position;


        for (int i = 0; i < m_OtherDrones.Length; i++)
        {
            if (m_Drone == m_OtherDrones[i].GetComponent<DroneController>())
            {
                droneNumber = i;
            }
        }

        leader = m_OtherDrones[leaderNumber].GetComponent<DroneController>();

        //  the list of gate groups and individual gates 
        var gateGroups = GameObject.FindGameObjectsWithTag("Target").ToList();
        // Reverse the list of gate groups, somehow need to do this...
        gateGroups.Reverse();

        Vector3 startPosition = transform.position;
        Vector3 previousPosition = startPosition;
        // Determine the gate number based on the Drone number (i)
        int gateNumber = GetGateNumberForDrone(droneNumber);


        List<BoxCollider> bcList = new List<BoxCollider>();

        List<GameObject> nodes = new List<GameObject>();
        Dictionary<BoxCollider, bool> colliderInflationStatus = new Dictionary<BoxCollider, bool>();

        // Loop through all gate groups
        for (int j = 0; j < gateGroups.Count; j++)
        {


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


            classNodes = new List<Node>();
            float y = 1f;
            GameObject gateGroup = gateGroups[j];
            Vector3 gatePosition = gateGroup.transform.GetChild(gateNumber).position;

            // This gives us the GameObject
            GameObject gate = gateGroup.transform.GetChild(gateNumber).gameObject;

            // add the gate to list for formation keeping later
            gates.Add(gate);



            Vector3 gateForward = gateGroup.transform.GetChild(gateNumber).forward;
            float gateWidth = 8.0f;
            // modify the gatepostion a bit for easier driving


            Vector3 gateRight = Quaternion.Euler(0, 90, 0) * gateForward;
            Vector3 off_set = gateRight * (gateWidth / 2);
            // Vector3 forwardOffset = gateForward * 1.0f;
            // Adjust nextGate position by offsets
            // Vector3 nextGate = gatePosition - off_set + forwardOffset;
            Vector3 nextGate = gatePosition - off_set;

            GameObject startNodeObject = GameObject.CreatePrimitive(PrimitiveType.Cube);
            startNodeObject.GetComponent<Renderer>().enabled = debug;
            Vector3 startNodePos = previousPosition;
            startNodePos.y = y;
            startNodeObject.transform.position = startNodePos;
            startNodeObject.layer = 2;
            nodes.Add(startNodeObject);


            GameObject endNodeObject = GameObject.CreatePrimitive(PrimitiveType.Cube);
            endNodeObject.GetComponent<Renderer>().enabled = debug;
            Vector3 endNodePos = nextGate;
            endNodePos.y = y;
            endNodeObject.transform.position = endNodePos;
            endNodeObject.layer = 2;
            nodes.Add(endNodeObject);
            Vector3 direction = endNodePos - startNodePos;
            direction.y = 0;
            float angleRadians = Mathf.Atan2(direction.z, direction.x);

            classNodes.Add(new Node(startNodePos, endNodePos, clampRot((m_Drone.transform.eulerAngles.y + 90) / 180 * Mathf.PI)));
            classNodes.Add(new Node(endNodePos, endNodePos, clampRot((m_Drone.transform.eulerAngles.y + 90) / 180 * Mathf.PI)));


            foreach (GameObject go in obstacleMap.obstacleObjects) if (!go.name.Equals("startSquare") && !go.name.Contains("targetGate"))
                {

                    BoxCollider bc = go.GetComponent<BoxCollider>();
                    Vector3 parentScale = go.transform.parent.transform.lossyScale;
                    Vector3 scale = go.transform.lossyScale;
                    Vector3 center = Vector3.Scale(go.transform.localPosition, parentScale);  // ...sition + bc.center, sca... but bc.center seems to be tiny all the time
                    center.y = y;

                    // Margin for making sure the edges can go around objects
                    Vector3 margin = new Vector3(0.01f, 0f, 0.01f);
                    Vector3 min = center - Vector3.Scale(bc.size / 2, scale) - margin;
                    min.y = y;
                    Vector3 max = center + Vector3.Scale(bc.size / 2, scale) + margin;
                    max.y = y;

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
                    go.layer = 0;
                }


            // Create visibility graph edges:
            float maxDist = maxNodeDistance;
            foreach (Node node in classNodes)
            {

                node.isChecked = true;
                Vector3 pos = node.position;
                foreach (Node otherNode in classNodes) if (!otherNode.isChecked && Vector3.Distance(pos, otherNode.position) <= maxDist)
                    {
                        Vector3 otherPos = otherNode.position;

                        RaycastHit hitInfo;
                        LayerMask mask = LayerMask.GetMask("Ignore Raycast");
                        bool raycastBool = Physics.Raycast(pos, otherPos - pos, out hitInfo, Vector3.Distance(pos, otherPos), ~mask);
                        if (!raycastBool)
                        {

                            node.neighbors.Add(otherNode);
                            otherNode.neighbors.Add(node);

                            GameObject edge = new GameObject();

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
            // here we define tightcorner
            foreach (Node n in my_path) if (n.parent != null)
                {
                    if (Mathf.Abs(n.angle - n.parent.angle) > Mathf.PI / 8)
                    {
                        n.parent.isTightCorner = true;
                    }
                }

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

            // white text for angle values, can keep it
            /*foreach (Node n in classNodes)
            {
                GameObject nodeee = new GameObject();
                nodeee.transform.position = n.position;
                nodeee.transform.localScale = new Vector3(3, 3, 3);
                TextMesh tm = nodeee.AddComponent<TextMesh>();
                tm.text = n.angle.ToString("#.#");
            }*/

            my_pathIndex++;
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
        
        bool allDronesPassed = true;

        foreach (Node n in masterPath)
        {
            Debug.DrawLine(n.position, n.position + new Vector3(Mathf.Cos(n.angle), 0, Mathf.Sin(n.angle)) * 3);
        }

        float maxMoveDistance = 0.05f;

        Vector3 DronePos2D = transform.position;
        DronePos2D.y = my_target.transform.position.y;
        // move more if the Drone is close
        maxMoveDistance += Mathf.Max(0f, 2f - Vector3.Distance(my_target.transform.position, DronePos2D)) / 2;


        if (Vector3.Dot(Vector3.Normalize(DronePos2D - my_target.transform.position), new Vector3(Mathf.Cos(masterPath[pathIndex].angle), 0, Mathf.Sin(masterPath[pathIndex].angle))) > -0.5)
        {
            maxMoveDistance += 0.05f;
        }

        // update the targets position, moving by a maximum of maxMoveDistance
        my_target.transform.position = Vector3.MoveTowards(my_target.transform.position, masterPath[pathIndex].position, maxMoveDistance);

        if (pathIndex < masterPath.Count - 1)
        {
            if (Vector3.Distance(my_target.transform.position, masterPath[pathIndex].position) < 0.1f && allDronesPassed)
            {
                pathIndex++;
            }
            /*if (masterPath[pathIndex].objectIsPast(DronePos2D)) // <--------------------------------------------
            {   

                Debug.Log("check------");
                int i = 1;
                while (!masterPath[pathIndex].objectIsPast(masterPath[pathIndex + i].position))
                {
                    i++;
                }
                pathIndex += i;
            }*/
        }

        Vector3 target_position = my_target.transform.position;
        target_velocity = (target_position - old_target_pos) / Time.fixedDeltaTime;
        old_target_pos = target_position;

        if (target_velocity.magnitude > maxSpeed)
        {
            target_velocity *= maxSpeed / target_velocity.magnitude;
        }

        // a PD-controller to get desired acceleration from errors in position and velocity
        Vector3 position_error = target_position - transform.position;
        Vector3 velocity_error = target_velocity - my_rigidbody.velocity;
        Vector3 desired_acceleration = k_p * position_error + k_d * velocity_error;
        Vector3 targetDirection = (target_position - transform.position).normalized;

        Debug.DrawLine(target_position, target_position + target_velocity, Color.red);
        Debug.DrawLine(transform.position, transform.position + my_rigidbody.velocity, Color.blue);
        Debug.DrawLine(transform.position, transform.position + desired_acceleration, Color.black);



        //  isAnyDroneTooClose,  lead to unsafe driving, but give faster IGT

        bool isAnyDroneTooClose = false;
        Vector3 brake = Vector3.zero;
        if (pathIndex != masterPath.Count - 1)
        {
            for (int i = 0; i < 5; i++)
            {
                if (pathIndex + i < masterPath.Count)
                {
                    if (masterPath[pathIndex + i].isTightCorner)
                    {
                        if (Vector3.Distance(my_target.transform.position, masterPath[pathIndex + i].position) < Vector3.Magnitude(my_rigidbody.velocity) / 2f)
                        {
                            if (Vector3.Magnitude(my_rigidbody.velocity) > 6 && !isAnyDroneTooClose)
                            {
                                brake = my_rigidbody.velocity / 2;
                            }
                        }
                        break;
                    }
                }
            }
        }

        if (currentGateIndex < gates.Count)
        {
            GameObject currentTargetGate = gates[currentGateIndex];
            Vector3 gatePosition = currentTargetGate.transform.position;
            Vector3 gateForward = currentTargetGate.transform.forward;
            Vector3 finalGatePosition = gates[gates.Count - 1].transform.position;


            foreach (GameObject drone in m_OtherDrones)
            {

                if (!HasPassedGate(gatePosition, gateForward, drone.transform.position))
                {
                    allDronesPassed = false;
                    // break;
                }

            }
            bool anyDroneSignificantlyBehind = false;
            bool allDronesAreAhead = true;

            if (allDronesPassed)
            {
                currentGateIndex++;
            }
            else
            {
                if (HasPassedGate(gatePosition, gateForward, transform.position))
                {
                    desired_acceleration = -my_rigidbody.velocity;
                    brake = Vector3.zero;
                }
            }
            float Distancefromdronetogate = DistanceToGate(transform.position);
            float Distancefromleadertogate = leader.GetComponent<AIP4FormationDrone>().DistanceToGate(leader.transform.position);


            // if any drone is ahead of the leader
            if (Distancefromleadertogate - Distancefromdronetogate > 1)
            {
                desired_acceleration -= Mathf.Abs(Distancefromleadertogate - Distancefromdronetogate) * my_rigidbody.velocity.normalized;
            }

            foreach (GameObject otherDrone in m_OtherDrones)
            {
                if (otherDrone != leader.gameObject)
                {
                    AIP4FormationDrone droneScript = otherDrone.GetComponent<AIP4FormationDrone>();
                    float distanceFromotherDroneToGate = droneScript.DistanceToGate(otherDrone.transform.position);
                    float distanceToOtherDrone = Vector3.Distance(leader.transform.position, otherDrone.transform.position);

                    if (distanceFromotherDroneToGate - Distancefromleadertogate > 1) // Check if any Drone is behind
                    {
                        anyDroneSignificantlyBehind = true;
                        allDronesAreAhead = false;
                    }
                    /*if (distanceToOtherDrone < 3f)
                    {
                        isAnyDroneTooClose = true;
                    }*/

                }
            }
            if (anyDroneSignificantlyBehind)
            {
                leader.GetComponent<AIP4FormationDrone>().shouldMove = false; // Encourage leader to slow down for others
            }
            if (allDronesAreAhead)
            {
                leader.GetComponent<AIP4FormationDrone>().shouldMove = true; // All Drones are close
            }
            if (!shouldMove)
            {
                brake = my_rigidbody.velocity;
            }

            // this is unsafe, but it saves 2 sec so------------- ^_^
            /*if (isAnyDroneTooClose)
            {
                desired_acceleration += 20f * my_rigidbody.velocity.normalized;
            }*/


        }
        m_Drone.Move(desired_acceleration.x - brake.x, desired_acceleration.z - brake.z);

    }

    // --- PATHFINDING ---
    #region
    private List<Node> AStar(List<Node> nodes, int startIdx, int endIdx)
    {
        // set start, end, and lists
        Node startNode = nodes[startIdx];
        Node goalNode = nodes[endIdx];
        List<Node> openList = new List<Node>();
        HashSet<Node> closedList = new HashSet<Node>();
        openList.Add(startNode);

        // loops until there is nothing in the openlist
        while (openList.Count > 0)
        {
            // sort by cost
            openList.Sort((node1, node2) => node1.fCost.CompareTo(node2.fCost));
            Node currNode = openList[0];
            closedList.Add(currNode);  // this node is done
            openList.Remove(currNode);  // remove from the open

            // if this node is the goal, set its node to standardised cube, then return and retrace the path
            if (currNode == goalNode)
            {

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

            // otherwise, go through neighbours and update list accordingly
            foreach (Node neighbor in currNode.neighbors) if (!closedList.Contains(neighbor))
                {
                    // if not in open list, set parent, cost, and add it to open
                    if (!openList.Contains(neighbor))
                    {
                        neighbor.setParent(currNode);
                        neighbor.updateCost();
                        openList.Add(neighbor);
                    }
                    else
                    {
                        // otherwise, create cost based on gCost and checking the cost
                        float newCost = currNode.gCost + neighbor.testCost(currNode, goalNode.position);
                        // update the cost if conditions met
                        if (newCost < neighbor.fCost || (newCost == neighbor.fCost && currNode.hCost < neighbor.hCost))
                        {
                            neighbor.setParent(currNode);
                            neighbor.updateCost();
                        }
                    }
                }
        }
        // no path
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
    // each Drone corresponds to a particular gate
    private int GetGateNumberForDrone(int droneNumber)
    {
        int gateNumber = -1; // Default to an invalid number in case droneNumber is not matched
        switch (droneNumber)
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

    bool HasPassedGate(Vector3 gatePosition, Vector3 gateForward, Vector3 DronePosition)
    {
        Vector3 fromGateToDrone = DronePosition - gatePosition;
        float forwardDistanceFromGate = Vector3.Dot(fromGateToDrone, gateForward);
        // Positive value means Drone is in front of the gate along its forward direction.
        return forwardDistanceFromGate > 0.3f;
    }
    public float DistanceToGate(Vector3 DronePosition)
    {
        if (currentGateIndex < gates.Count)
        {
            Vector3 gatePosition = gates[currentGateIndex].transform.position;
            Vector3 gateforward = gates[currentGateIndex].transform.forward;

            // Vector3 forwardOffset = gateforward * 1f;
            float gateWidth = 8.0f;
            Vector3 gateRight = Quaternion.Euler(0, 90, 0) * gateforward;


            // Vector3 gateRight = Quaternion.Euler(0, 90, 0) * gateforward;
            Vector3 off_set = gateRight * (gateWidth / 2);
            Vector3 gateposition_adj = gatePosition - off_set;

            // Vector3 gateposition_adj = gatePosition - off_set + forwardOffset;
            Debug.DrawLine(gateposition_adj, DronePosition, Color.green, duration: 1f);
            return Vector3.Distance(DronePosition, gateposition_adj);
        }

        return 20f;
    }
    // Not being used right now
    float CalculateDistanceToDroneInFront()
    {

        float startOffsetDistance = 1.0f;

        Vector3 startPosition = transform.position + transform.forward * startOffsetDistance;

        // Cast a sphere forward from the Drone to detect the Drone in front
        didSphereCastHit = Physics.SphereCast(startPosition, sphereCastRadius, transform.forward, out sphereCastHit, sphereCastDistance);

        // Check if the hit object is tagged as a Drone
        if (didSphereCastHit && sphereCastHit.collider.CompareTag("Player"))
        {
            // Return the distance to the Drone in front
            return sphereCastHit.distance;
        }

        return 10; // Default distance when no Drone is in front within the cast distance
    }
    void OnDrawGizmos()
    {
        Gizmos.color = Color.blue; // Starting point color

        float startOffsetDistance = 1.0f;
        Vector3 startPosition = transform.position + transform.forward * startOffsetDistance;


        Gizmos.color = Color.red; // Hit point color

        if (didSphereCastHit)
        {
            // Draw the end sphere at the hit location
            Gizmos.DrawWireSphere(sphereCastHit.point, sphereCastRadius);

            // Optionally draw a line representing the cast
            Gizmos.DrawLine(startPosition, sphereCastHit.point);
        }
    }
    #endregion
}