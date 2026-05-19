using System.Collections.Generic;
using UnityEngine;
using Scripts.Map;
using Scripts.Game;
using Scripts.Vehicle;
using System.Linq;
using System;

[RequireComponent(typeof(DroneController))]
public class AIP2TrafficDrone : MonoBehaviour
{
    private DroneController m_Drone; // the car controller we want to use
    private Rigidbody my_rigidbody;
    private BoxCollider my_boxCollider;
    private GameObject[] m_Otherdrones;
    private GameObject[] obstacleObjects;

    public int carNumber;
    public GameObject my_target;
    public LineOfSightGoal m_CurrentGoal;
    public Vector3 target_velocity;
    private List<Node> my_path;
    private int pathIndex = 0;
    private List<Node> classNodes;

    private bool pathDebug = true;

    private bool gridDebug = true;

    private bool vehicleDebug = true;

    private bool availableVelocitiesDebug = true;

    private bool tempDebug = false;

    float inflation = 4.5f;

    float circleRadius = 7f;

    float maxNodeDistance = 2000f;

    private float neighbourRadius = 50f;

    private float agentRadius = 3f;

    private float obstacleRadius = 3f;

    private float timeHorizon = 10.0f;

    private int angleResolution = 10;

    private int velocityResolution = 10;
    private int velocityStart;

    private float drawSize = 0.3f;

    private float pathWeight = 0.01f;



    private float k_p = 0.1f;

    private float k_d = 2f;

    private float maxSpeed = 20f;

    private void Start()
    {
        // get the car controller and rigidbody
        m_Drone = GetComponent<DroneController>();
        my_rigidbody = GetComponent<Rigidbody>();
        my_boxCollider = transform.GetChild(0).GetChild(1).GetComponent<BoxCollider>();  // get the ColliderBottom

        // update list of cars
        m_Otherdrones = GameObject.FindGameObjectsWithTag("Player");

        // find the index of this car
        for (int i = 0; i < m_Otherdrones.Length; i++)
        {
            // if this is the current game object, skip
            if (m_Otherdrones[i] == gameObject)
            {
                carNumber = i;
                break;
            }
        }

        // initialise velocity start for VOs later
        velocityStart = (int)Mathf.Ceil(velocityResolution / 5f);

        // get the obstacle map
        ObstacleMapManager m_ObstacleMapManager = FindObjectOfType<ObstacleMapManager>();
        ObstacleMap obstacleMap = m_ObstacleMapManager.ObstacleMap; //Is not a MonoBehavior, so cannot fetch in the same fashion!


        // get all the obstacle objects
        // make sure we dont look at road, start, or goal
        obstacleObjects = obstacleMap.obstacleObjects.Where(go => (!go.name.Contains("startSquare") && !go.name.Contains("goalCoin"))).ToArray();

        // get current goal
        m_CurrentGoal = (LineOfSightGoal)FindObjectOfType<GameManagerA2>().vehicleToGoalMapping[gameObject]; // gameObject is not an index, but a key

        // set the target position to the goals, and create the sphere primitive target
        Vector3 targetPosition = m_CurrentGoal.targetPosition; // World Coordinates
        my_target = GameObject.CreatePrimitive(PrimitiveType.Sphere);
        my_target.GetComponent<Renderer>().enabled = gridDebug;
        SphereCollider sc = my_target.GetComponent<SphereCollider>();
        sc.enabled = false;

        // create and store inflated box colliders around obstacles
        List<BoxCollider> bcList = new List<BoxCollider>();

        // Before the loop where you modify the colliders
        Dictionary<BoxCollider, Vector3> originalSizes = new Dictionary<BoxCollider, Vector3>();

        // make sure we dont look at road, start, or goal
        foreach (GameObject go in obstacleObjects)
        {
            // create / activate the box collider
            BoxCollider bc = go.GetComponent<BoxCollider>();
            if (bc == null)
            {
                bc = go.AddComponent<BoxCollider>();
            }
            else
            {
                bc.enabled = true;
            }
            // Store the original size before any modifications
            originalSizes[bc] = bc.size;
            // if it is a block, must account slightly differently
            if (go.name.Equals("block"))
            {
                bc.size = new Vector3(bc.size.x * 0.85f, 1, bc.size.z * 0.85f);
            }
            // add on the inflation and store
            bc.size += new Vector3(inflation / go.transform.lossyScale.x, 0, inflation / go.transform.lossyScale.z);
            bcList.Add(bc);
        }
        foreach (var entry in originalSizes)
        {
            BoxCollider bc = entry.Key;
            Vector3 originalSize = entry.Value;

            // Reset the size of the collider to its original dimensions
            bc.size = originalSize;
        }

        // create visibility graph nodes:
        List<GameObject> nodes = new List<GameObject>();
        classNodes = new List<Node>();
        float y = 1f;

        // add the start node at transform
        GameObject startNode = GameObject.CreatePrimitive(PrimitiveType.Cube);
        startNode.GetComponent<Renderer>().enabled = pathDebug;
        Vector3 startNodePos = transform.position;
        startNodePos.y = y;
        startNode.transform.position = startNodePos;
        startNode.layer = 2;
        nodes.Add(startNode);

        // add the end node at target
        GameObject endNode = GameObject.CreatePrimitive(PrimitiveType.Cube);
        startNode.GetComponent<Renderer>().enabled = pathDebug;
        Vector3 endNodePos = targetPosition;
        endNodePos.y = y;
        endNode.transform.position = endNodePos;
        endNode.layer = 2;
        nodes.Add(endNode);

        // add to list, clamp angle of start to between -pi, +pi
        classNodes.Add(new Node(startNodePos, endNodePos, clampRot(Mathf.Deg2Rad * (m_Drone.transform.eulerAngles.y + 90))));
        classNodes.Add(new Node(endNodePos, endNodePos));

        // add nodes at corners of objects
        foreach (GameObject go in obstacleObjects)
        {
            // get this box collider and parent properties
            BoxCollider bc = go.GetComponent<BoxCollider>();
            Vector3 parentScale = go.transform.parent.transform.lossyScale;
            Vector3 scale = go.transform.lossyScale;
            Vector3 center = Vector3.Scale(go.transform.localPosition, parentScale);
            center.y = y;

            // Margin for making sure the edges can go around objects
            Vector3 margin = new Vector3(0.01f, 0f, 0.01f);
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

                // Make sure no nodes are inside any boxcollider (with margin/leniancy)
                bool isCorner = false;
                foreach (BoxCollider bColl in bcList) if (bColl != bc)
                    {
                        if (Vector3.Magnitude(bColl.ClosestPoint(corner) - corner) <= 2 * Vector3.Magnitude(margin))
                        {
                            isCorner = true;
                            break;
                        }
                    }

                // if no nodes inside this box collider, can add one at the corner
                if (!isCorner)
                {
                    GameObject node = GameObject.CreatePrimitive(PrimitiveType.Cube);
                    node.GetComponent<Renderer>().enabled = gridDebug;
                    node.transform.position = corner;
                    node.layer = 2;
                    nodes.Add(node);

                    classNodes.Add(new Node(corner, endNodePos));
                }
            }
            // reset layer
            go.layer = 0;
        }

        // Disable collision of nodes
        foreach (GameObject node in nodes)
        {
            BoxCollider bc = node.GetComponent<BoxCollider>();
            bc.enabled = false;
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
                        if (!pathDebug)
                        {
                            LineRenderer lr = edge.AddComponent<LineRenderer>();
                            lr.widthMultiplier = 2f;
                            lr.SetPosition(0, node.position);
                            lr.SetPosition(1, otherNode.position);
                        }
                    }
                }
        }

        // Disable inflated box colliders
        foreach (GameObject go in obstacleObjects)
        {
            BoxCollider bc = go.GetComponent<BoxCollider>();
            bc.enabled = false;
        }


        // A*
        my_path = AStar(classNodes, 0, 1);
        // make sure we have a path
        if (my_path == null)
        {
            Debug.LogError("my_path is null");

            return;
        }

        // draw edges in the path
        Node prevN = my_path[0];
        foreach (Node n in my_path)
        {
            GameObject pathEdge = new GameObject();
            LineRenderer lr = pathEdge.AddComponent<LineRenderer>();
            lr.widthMultiplier = 1f;
            lr.SetPosition(0, prevN.position);
            lr.SetPosition(1, n.position);
            lr.enabled = pathDebug;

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
                // get the circle
                GameObject circle = GameObject.CreatePrimitive(PrimitiveType.Sphere);
                circle.GetComponent<Renderer>().enabled = gridDebug;
                // get directions to previous and next nodes
                Vector3 nextDir = new Vector3(-Mathf.Cos(my_path[i].angle), 0, -Mathf.Sin(my_path[i].angle));
                Vector3 prevDir = new Vector3(Mathf.Cos(my_path[i + 1].angle), 0, Mathf.Sin(my_path[i + 1].angle));
                Vector3 orthPrevDir = new Vector3(Mathf.Cos(my_path[i + 1].angle + Mathf.PI / 2), 0, Mathf.Sin(my_path[i + 1].angle + Mathf.PI / 2));
                orthPrevDir *= Mathf.Sign(Vector3.Dot(nextDir, orthPrevDir));
                // get bisector, center, and offset for this node
                Vector3 bisector = Vector3.Normalize(nextDir + prevDir);
                Vector3 center = my_path[i].position;
                float offset = circleRadius / Mathf.Abs(Mathf.Sin((my_path[i + 1].angle - (my_path[i].angle - Mathf.PI)) / 2));
                center += bisector * (offset);
                // update the circle based on these
                circle.transform.position = center;
                circle.transform.localScale = new Vector3(circleRadius * 2, 0.01f, circleRadius * 2);
                circle.GetComponent<SphereCollider>().enabled = gridDebug;

                // get nNodes amount of circle nodes, define their position and angle
                float thMax = 2 * Mathf.Acos(circleRadius / offset);
                thMax *= -Mathf.Sign(Mathf.Sin(my_path[i].angle - my_path[i + 1].angle));
                int nNodes = 14;
                GameObject temp = new GameObject();
                temp.transform.SetParent(circle.transform);
                temp.transform.localPosition = -orthPrevDir / 2;
                List<Node> circleNodes = new List<Node>();
                for (int j = 0; j < nNodes + 1; j++)
                {
                    circleNodes.Add(new Node(temp.transform.position, endNodePos));
                    circleNodes[j].isTightCorner = true;
                    circle.transform.eulerAngles += new Vector3(0, thMax * 180 / Mathf.PI / nNodes, 0);
                }
                // create cube primitive around it
                foreach (Node n in circleNodes)
                {
                    GameObject no = GameObject.CreatePrimitive(PrimitiveType.Cube);
                    no.GetComponent<Renderer>().enabled = gridDebug;
                    no.transform.position = n.position;
                    BoxCollider bc = no.GetComponent<BoxCollider>();
                    bc.enabled = false;
                }
                // add the circle nodes to the path
                circleNodes.Reverse();
                my_path.RemoveAt(i);
                my_path.InsertRange(i, circleNodes);
                i += nNodes;
                circle.GetComponent<SphereCollider>().enabled = false;
            }

        // set parents of each node sequentially
        for (int i = 1; i < my_path.Count; i++)
        {
            my_path[i].setParent(my_path[i - 1]);
        }

        // make sure no nodes are past their child nodes
        for (int i = 1; i < my_path.Count - 1; i++)
        {
            if (!my_path[i].objectIsPast(my_path[i + 1].position))
            {
                my_path.RemoveAt(i);
                i--;
            }
        }

        // set the current target position to start
        my_target.transform.position = my_path[0].position;
        pathIndex++;
    }

    private void FixedUpdate()
    {
        // if this vehicle is done, stop
        if (m_CurrentGoal.IsAchieved())
        {
            // get acceleration to move
            Vector3 accelerationStop = k_d * -my_rigidbody.velocity;
            m_Drone.Move(accelerationStop.x, accelerationStop.z);
            return;
        }



        // update target
        my_target.transform.position = my_path[pathIndex].position;


        // if close to target or past it, switch
        if (Vector3.Distance(transform.position, my_path[pathIndex].position) < 4f || my_path[pathIndex].objectIsPast(transform.position))
        {
            pathIndex++;
        }
        // get the current target position and velocity
        Vector3 target_position = my_target.transform.position;
        target_velocity = target_position - transform.position;
        // make sure target velocity is not above max speed
        if (target_velocity.magnitude > maxSpeed)
        {
            target_velocity *= maxSpeed / target_velocity.magnitude;
        }

        try
        {
            // get neighbours in radius
            Rigidbody[] carNeighbours = GetNeighboursInRadius(m_Otherdrones, neighbourRadius);
            GameObject[] obstacleNeighbours = GetObstaclesInRadius(obstacleObjects, neighbourRadius);
            // Update agent's velocity
            target_velocity = RVOUpdate(my_rigidbody.velocity, transform.position, target_velocity, carNeighbours, obstacleNeighbours);
        }
        catch (NullReferenceException)
        {
            Debug.Log("No neighbours");
        }

        // a PD-controller to get desired acceleration from errors in position and velocity
        Vector3 position_error = target_position - transform.position;
        Vector3 velocity_error = target_velocity - my_rigidbody.velocity;
        Vector3 desired_acceleration = k_p * position_error + k_d * velocity_error;

        if (pathIndex != my_path.Count - 1)
        {
            for (int i = 0; i < 5; i++)
            {
                if (pathIndex + i < my_path.Count)
                {
                    if (my_path[pathIndex + i].isTightCorner)
                    {

                        if (Vector3.Magnitude(my_rigidbody.velocity) > 8)
                        {
                            desired_acceleration -= my_rigidbody.velocity / 2;
                        }

                        break;
                    }
                }
            }
        }
        // move drone

        m_Drone.Move(desired_acceleration.x, desired_acceleration.z);

        if (vehicleDebug)
        {
            // debug showing
            // red: desired velocity
            // blue: current velocity
            // black: desired acceleration
            Debug.DrawLine(transform.position + 3.0f * Vector3.up, transform.position + my_rigidbody.velocity + 3.0f * Vector3.up, Color.blue);
            Debug.DrawLine(transform.position + 3.0f * Vector3.up, transform.position + desired_acceleration + 3.0f * Vector3.up, Color.black);
            Debug.DrawLine(transform.position + 3.0f * Vector3.up, transform.position + target_velocity + 3.0f * Vector3.up, Color.red);  // note we are adding a buffer on the y-direction so it appears above the vehicle
        }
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

            // if this node is the goal, return and retrace the path
            if (currNode == goalNode)
            {
                // Debug.Log("Goal!!");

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

        // draw the nodes in the path
        foreach (Node n in path)
        {
            GameObject drawNode = GameObject.CreatePrimitive(PrimitiveType.Cube);
            drawNode.GetComponent<Renderer>().enabled = pathDebug;
            drawNode.transform.position = n.position;
            drawNode.layer = 2;
            drawNode.transform.localScale = new Vector3(2, 2, 2);
            BoxCollider bc = drawNode.GetComponent<BoxCollider>();
            bc.enabled = false;
        }

        return path;
    }

    // keeps values between -pi, +pi
    public float clampRot(float radians)
    {
        return ((radians + Mathf.PI) % (2 * Mathf.PI)) - Mathf.PI;
    }
    #endregion

    // --- VELOCITY OBSTACLES ---
    #region
    // get the neighbours to us depending on travel distance
    private Rigidbody[] GetNeighboursInRadius(GameObject[] otherdrones, float radius)
    {
        // pass through each car in list, and add to neighbours if they fulfill condition
        List<int> neighbourIndices = new List<int>();
        for (int i = 0; i < otherdrones.Length; i++)
        {
            // if this is the current game object, skip
            if (otherdrones[i] == gameObject || otherdrones[i].GetComponent<AIP2TrafficDrone>().m_CurrentGoal.IsAchieved()) { continue; }
            // find the distance from this car to current, if in radius, its a neighbour
            float dist = Vector3.Distance(otherdrones[i].transform.position, transform.position);
            if (dist <= radius)
            {
                neighbourIndices.Add(i);
            }
        }
        Rigidbody[] neighbours = new Rigidbody[neighbourIndices.Count];
        int j = 0;
        foreach (int index in neighbourIndices)
        {
            neighbours[j] = otherdrones[index].GetComponent<Rigidbody>();
            j++;
        }
        return neighbours;
    }

    private GameObject[] GetObstaclesInRadius(GameObject[] obstacles, float radius)
    {
        // pass through each car in list, and add to neighbours if they fulfill condition
        List<int> neighbourIndices = new List<int>();
        for (int i = 0; i < obstacles.Length; i++)
        {
            // find the distance from this car to current, if in radius, its a neighbour
            float dist = Vector3.Distance(obstacles[i].transform.position, transform.position);
            if (dist <= radius)
            {
                neighbourIndices.Add(i);
            }
        }
        GameObject[] neighbours = new GameObject[neighbourIndices.Count];
        int j = 0;
        foreach (int index in neighbourIndices)
        {
            neighbours[j] = obstacles[index];
            j++;
        }
        return neighbours;
    }

    // get the neighbours to us depending on travel time
    private Rigidbody[] GetNeighboursInTime(GameObject[] otherdrones, Vector3 currentVelocity, float time)
    {
        // pass through each car in list, and add to neighbours if they fulfill condition
        List<int> neighbourIndices = new List<int>();
        for (int i = 0; i < otherdrones.Length; i++)
        {
            // if this is the current game object, skip
            if (otherdrones[i] == gameObject) { continue; }
            // find the distance from this car to current, if in radius, its a neighbour
            float dist = Vector3.Distance(otherdrones[i].transform.position, transform.position);
            if ((dist - (agentRadius + obstacleRadius)) / currentVelocity.magnitude <= time)
            {
                neighbourIndices.Add(i);
            }
        }
        Rigidbody[] neighbours = new Rigidbody[neighbourIndices.Count];
        int j = 0;
        foreach (int index in neighbourIndices)
        {
            neighbours[j] = otherdrones[index].GetComponent<Rigidbody>();
            j++;
        }
        return neighbours;
    }

    // return the best velocity depending on the current velocity, position, preferred velocity, and surrounding obstacles
    Vector3 RVOUpdate(Vector3 currentVelocity, Vector3 currentPosition, Vector3 preferredVelocity, Rigidbody[] vehicles, GameObject[] obstacles)
    {
        // calculate the cars current turn angle
        float currentTurnAngle = Mathf.Atan2(currentVelocity.z, currentVelocity.x);

        // get velocity obstacle for each obstacle
        List<VO> allVO = new List<VO>();
        // do the loop for vehicles
        foreach (Rigidbody vehicle in vehicles)
        {
            Vector3 obstaclePosition = vehicle.position;
            Vector3 obstacleVelocity = vehicle.velocity;

            // using RVO
            // VO is just the obstacle velocity, RVO is the average of obstacle and current
            // get translation between
            Vector3 translationBA = (obstacleVelocity + currentVelocity) / 2f;
            // get distance, fix distance if it is less than the radius (adding two radius together)
            float distanceBA = Vector3.Distance(obstaclePosition, currentPosition);
            if (distanceBA < agentRadius + obstacleRadius)
            {
                distanceBA = agentRadius + obstacleRadius;
            }
            // get angle between, angle left and right
            Vector3 relativeObstaclePosition = obstaclePosition - currentPosition;
            float thetaBA = Mathf.Atan2(relativeObstaclePosition.z, relativeObstaclePosition.x);
            float thetaBADiff = Mathf.Asin((agentRadius + obstacleRadius) / distanceBA);
            float thetaBALeft = thetaBA + thetaBADiff;
            float thetaBARight = thetaBA - thetaBADiff;

            // create the velocity obstacle
            VO newVO = new VO(translationBA, thetaBALeft, thetaBARight, obstaclePosition, agentRadius + obstacleRadius, "vehicle");
            allVO.Add(newVO);
        }

        // and now for obstacles
        foreach (GameObject obstacle in obstacles)
        {
            Vector3 obstaclePosition = obstacle.transform.position;
            MeshCollider objectMesh = obstacle.GetComponent<MeshCollider>();
            Bounds objectBounds = objectMesh.bounds;
            float objectSizeFromThisDirection = Vector3.Distance(objectBounds.ClosestPoint(currentPosition), obstaclePosition) + 2f;

            // get translation between
            Vector3 translationBA = currentVelocity;
            // get distance, fix distance if it is less than the combined size
            float distanceBA = Vector3.Distance(obstaclePosition, currentPosition);
            if (distanceBA < agentRadius + objectSizeFromThisDirection)
            {
                distanceBA = agentRadius + objectSizeFromThisDirection;
            }
            // get angle between, angle left and right
            Vector3 relativeObstaclePosition = obstaclePosition - currentPosition;
            float thetaBA = Mathf.Atan2(relativeObstaclePosition.z, relativeObstaclePosition.x);
            float thetaBADiff = Mathf.Asin((agentRadius + objectSizeFromThisDirection) / distanceBA);
            float thetaBALeft = thetaBA + thetaBADiff;
            float thetaBARight = thetaBA - thetaBADiff;

            // create the velocity obstacle
            VO newVO = new VO(translationBA, thetaBALeft, thetaBARight, obstaclePosition, agentRadius + objectSizeFromThisDirection, "obstacle");
            allVO.Add(newVO);
        }

        // get the usable velocity
        Vector3 newVelocity = FindIntersectVelocity(currentPosition, currentTurnAngle, preferredVelocity, allVO);

        return newVelocity;
    }

    // find what velocity best matches the preferred but is still valid (or zero)
    Vector3 FindIntersectVelocity(Vector3 currentPosition, float currentTurnAngle, Vector3 preferredVelocity, List<VO> allVO)
    {
        List<Vector3> suitableVelocities = new List<Vector3>();
        List<float> suitableVelocitiesHCost = new List<float>();
        List<Vector3> unsuitableVelocities = new List<Vector3>();
        List<float> unsuitableVelocitiesHCost = new List<float>();

        Vector3 newVelocity;
        bool suitable;

        // check through discrete changes in direction and speed
        for (int i = -angleResolution; i < angleResolution; i++)
        {
            // check angle from our current
            float theta = Mathf.Atan2(transform.forward.z, transform.forward.x) + i * Mathf.PI / (angleResolution);

            for (int j = velocityStart; j < velocityResolution; j++)
            {
                // create new velocity depending on max
                float radius = (j * maxSpeed / velocityResolution);
                newVelocity = new Vector3(radius * Mathf.Cos(theta), preferredVelocity.y, radius * Mathf.Sin(theta));

                // check if a velocity is suitable (can be used)
                float hCost;
                (suitable, hCost) = CheckVelocity(allVO, newVelocity, currentPosition, currentTurnAngle);

                // add accordingly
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

                // debug: possible directions
                if (availableVelocitiesDebug)
                {
                    // cyan: suitable
                    // gray: unsuitable
                    Color drawColor = suitable ? Color.cyan : Color.gray;
                    Vector3 drawBuffer = new Vector3(drawSize, 0.0f, drawSize);
                    Debug.DrawLine(transform.position + newVelocity - drawBuffer + 3.0f * Vector3.up, transform.position + newVelocity + drawBuffer + 3.0f * Vector3.up, drawColor);
                    drawBuffer.Set(-drawBuffer.x, drawBuffer.y, drawBuffer.z);
                    Debug.DrawLine(transform.position + newVelocity - drawBuffer + 3.0f * Vector3.up, transform.position + newVelocity + drawBuffer + 3.0f * Vector3.up, drawColor);
                }
            }
        }

        // get the velocity we will use by comparing usable to the preferred
        Vector3 usedVelocity;
        if (suitableVelocities.Count > 0)
        {
            // Initialize variables to keep track of the minimum cost and the corresponding vector
            float minCost = float.MaxValue;
            usedVelocity = suitableVelocities[0];

            // Iterate through each vector in the list
            int index = 0;
            foreach (Vector3 velocity in suitableVelocities)
            {
                // Calculate the cost using the current velocity and the preferred velocity and the HCost
                float distance = Vector3.Distance(velocity, preferredVelocity);
                float cost = pathWeight * Vector3.Distance(velocity, preferredVelocity) + (1f - pathWeight) * suitableVelocitiesHCost[index];

                // If the cost of this velocity is smaller than the current minimum cost \
                // update the minimum cost and store the current velocity as the closest vector
                if (cost < minCost)
                {
                    minCost = cost;
                    usedVelocity = velocity;
                }
                index++;
            }

            if (availableVelocitiesDebug)
            {
                // draw in red the velocity we chose
                Vector3 drawBuffer = new Vector3(drawSize, 0.0f, drawSize);
                Debug.DrawLine(transform.position + usedVelocity - drawBuffer + 3.0f * Vector3.up, transform.position + usedVelocity + drawBuffer + 3.0f * Vector3.up, Color.red);
                drawBuffer.Set(-drawBuffer.x, drawBuffer.y, drawBuffer.z);
                Debug.DrawLine(transform.position + usedVelocity - drawBuffer + 3.0f * Vector3.up, transform.position + usedVelocity + drawBuffer + 3.0f * Vector3.up, Color.red);

                // Debug.Log("Found a suitable velocity!");
            }
        }
        else
        {
            float hCost;
            // otherwise, stop
            newVelocity = Vector3.zero;
            (_, hCost) = CheckVelocity(allVO, newVelocity, currentPosition, currentTurnAngle, false);
            unsuitableVelocities.Add(newVelocity);
            unsuitableVelocitiesHCost.Add(hCost);
            // or go backwards at max speed
            newVelocity = maxSpeed * -transform.forward;
            (_, hCost) = CheckVelocity(allVO, newVelocity, currentPosition, currentTurnAngle, false);
            unsuitableVelocities.Add(newVelocity);
            unsuitableVelocitiesHCost.Add(hCost);

            // Initialize variables to keep track of the minimum cost and the corresponding vector
            float minCost = float.MaxValue;
            usedVelocity = unsuitableVelocities[0];

            // Iterate through each vector in the list
            int index = 0;
            foreach (Vector3 velocity in unsuitableVelocities)
            {
                // get cost
                float cost = unsuitableVelocitiesHCost[index];

                // If the cost of this velocity is smaller than the current minimum cost \
                // update the minimum cost and store the current velocity as the closest vector
                if (cost < minCost)
                {
                    minCost = cost;
                    usedVelocity = velocity;
                }
                index++;
            }

            if (availableVelocitiesDebug)
            {
                // yellow debug lines to let us know if velocities is unsuitable visually
                Debug.DrawLine(transform.position - transform.forward + 3.0f * Vector3.up, transform.position + transform.forward + 3.0f * Vector3.up, Color.yellow);
                Debug.DrawLine(transform.position - transform.right + 3.0f * Vector3.up, transform.position + transform.right + 3.0f * Vector3.up, Color.yellow);
                // Debug.Log("No suitable velocity, choosing velocity with lowest VO cost.");

                // draw in grey the zero and max velocities
                Vector3 drawBuffer = new Vector3(drawSize, 0.0f, drawSize);
                Debug.DrawLine(transform.position + Vector3.zero - drawBuffer + 3.0f * Vector3.up, transform.position + Vector3.zero + drawBuffer + 3.0f * Vector3.up, Color.gray);
                drawBuffer.Set(-drawBuffer.x, drawBuffer.y, drawBuffer.z);
                Debug.DrawLine(transform.position + Vector3.zero - drawBuffer + 3.0f * Vector3.up, transform.position + Vector3.zero + drawBuffer + 3.0f * Vector3.up, Color.gray);
                drawBuffer = new Vector3(drawSize, 0.0f, drawSize);
                Debug.DrawLine(transform.position + (maxSpeed * -transform.forward) - drawBuffer + 3.0f * Vector3.up, transform.position + (maxSpeed * -transform.forward) + drawBuffer + 3.0f * Vector3.up, Color.gray);
                drawBuffer.Set(-drawBuffer.x, drawBuffer.y, drawBuffer.z);
                Debug.DrawLine(transform.position + (maxSpeed * -transform.forward) - drawBuffer + 3.0f * Vector3.up, transform.position + (maxSpeed * -transform.forward) + drawBuffer + 3.0f * Vector3.up, Color.gray);

                // draw in red the velocity we chose
                drawBuffer = new Vector3(drawSize, 0.0f, drawSize);
                Debug.DrawLine(transform.position + usedVelocity - drawBuffer + 3.0f * Vector3.up, transform.position + usedVelocity + drawBuffer + 3.0f * Vector3.up, Color.red);
                drawBuffer.Set(-drawBuffer.x, drawBuffer.y, drawBuffer.z);
                Debug.DrawLine(transform.position + usedVelocity - drawBuffer + 3.0f * Vector3.up, transform.position + usedVelocity + drawBuffer + 3.0f * Vector3.up, Color.red);
            }
        }

        return usedVelocity;
    }

    // check if a velocity is suitable and return its distance cost
    (bool, float) CheckVelocity(List<VO> allVO, Vector3 newVelocity, Vector3 currentPosition, float currentTurnAngle, bool useModel = false)
    {
        // we sometimes dont want to use the motion model
        Vector3 motionVelocity;
        if (useModel)
        {
            // use motion model to get velocity we will actually move
            float thetadot = 0;
            if (newVelocity.x != 0)
            {
                thetadot = newVelocity.magnitude * (newVelocity.z / newVelocity.x) / agentRadius;
            }
            float xdot = newVelocity.magnitude * Mathf.Cos((currentTurnAngle + thetadot));
            float zdot = newVelocity.magnitude * Mathf.Sin((currentTurnAngle + thetadot));
            motionVelocity = new Vector3(xdot, 0f, zdot);
        }
        else
        {
            motionVelocity = newVelocity;
        }

        bool suitable = true;
        float hCost = 0f;

        // if we hit a block in this direction, bad
        RaycastHit hitInfo;
        if (Physics.Raycast(transform.position, motionVelocity.normalized, out hitInfo, motionVelocity.magnitude))
        {
            return (false, float.MaxValue);
        }

        // check through each VO
        foreach (VO newVO in allVO)
        {
            // get VO params
            Vector3 translationBA = newVO.translationBA;
            float thetaLeft = newVO.thetaLeft;
            float thetaRight = newVO.thetaRight;
            Vector3 obstaclePosition = newVO.obstaclePosition;
            float totalRadius = newVO.totalRadius;
            string type = newVO.type;

            // get differences
            Vector3 difference = motionVelocity + translationBA;
            float thetaDifference = Mathf.Atan2(difference.z, difference.x);

            // check if this theta is in between those (velocity invalid)
            // also check that time to collision is in the relevant range (if it is less than the total radius, set it to it)
            float distanceToCollision = Mathf.Max(totalRadius, Vector3.Distance(obstaclePosition, currentPosition + motionVelocity) - totalRadius);

            // add a cost based on the distance to collision
            hCost += 1f / Mathf.Abs(distanceToCollision);
            if (IsBetween(thetaDifference, thetaLeft, thetaRight) && ((distanceToCollision / motionVelocity.magnitude) <= timeHorizon))
            {
                suitable = false;
                break;
            }
        }

        return (suitable, hCost);
    }

    // check if an angle is between two other angles
    bool IsBetween(float thetaCheck, float thetaLeft, float thetaRight)
    {
        float angleThreshold = 0.1f;
        if (Mathf.Abs(thetaRight - thetaLeft) <= Mathf.PI)
        {
            if (thetaRight <= thetaCheck && thetaCheck <= thetaLeft)
            {
                return (thetaRight - angleThreshold <= thetaCheck) && (thetaCheck <= thetaLeft + angleThreshold);
            }
            else
            {
                return false;
            }
        }
        else
        {
            if (thetaLeft < 0 && thetaRight > 0)
            {
                thetaLeft += 2 * Mathf.PI;
                if (thetaCheck < 0)
                {
                    thetaCheck += 2 * Mathf.PI;
                }
                if (thetaRight <= thetaCheck && thetaCheck <= thetaLeft)
                {
                    return true;
                }
                else
                {
                    return false;
                }
            }
            else
            {
                thetaRight += 2 * Mathf.PI;
                if (thetaCheck < 0)
                {
                    thetaCheck += 2 * Mathf.PI;
                }
                if (thetaLeft <= thetaCheck && thetaCheck <= thetaRight)
                {
                    return true;
                }
                else
                {
                    return false;
                }
            }
        }
    }
    #endregion
}