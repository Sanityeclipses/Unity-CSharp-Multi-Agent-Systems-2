//#define C_SPACE_OBSTACLE_MAP
//#define DEBUG_BOUNDS
using System.Collections.Generic;
using UnityEngine;
using System;

using Scripts.Map;
using Vector2 = UnityEngine.Vector2;
using Vector3 = UnityEngine.Vector3;
using System.IO;

public class Astar_Node
{
    public Vector2 GridPosition { get; set; }
    public List<Astar_Node> Neighbors { get; set; }

    public Astar_Node(Vector2 gridPos)
    {
        GridPosition = gridPos;
        Neighbors = new List<Astar_Node>();
    }

    public static float Distance(Astar_Node a, Astar_Node b)
    {
        return Vector2.Distance(a.GridPosition, b.GridPosition);
    }

    public static Vector2 RoundVector2(Vector2 vector)
    {
        return new Vector2((float)Math.Round(vector.x, 3), (float)Math.Round(vector.y, 3));
    }
}

public class State
{
    public Astar_Node CurrentAstar_Node;
    public float Cost;
    public State Parent;
    public float TotalEstimate;

    public State(Astar_Node Astar_Node, float cost, State parent)
    {
        CurrentAstar_Node = Astar_Node;
        Cost = cost;
        Parent = parent;
    }
}

public class StatePriorityQueue
{
    private List<State> elements = new List<State>();

    public int Count => elements.Count;

    public void Add(State state)
    {
        elements.Add(state);
        elements.Sort((a, b) => a.TotalEstimate.CompareTo(b.TotalEstimate));
    }

    public State Pop()
    {
        var item = elements[0];
        elements.RemoveAt(0);
        return item;
    }
}

public class AStar
{
    private Dictionary<Vector2, Astar_Node> m_Graph;
    private Vector2 m_StartPosition;    //local
    private Vector2 m_GoalPosition;
    private MapManager m_MapManager;
    private ObstacleMap m_ObstacleMap;
    private bool m_Initialized = false;
    private List<Astar_Node> m_Path;
    private float m_Clearance = 2f;
    private bool m_ConnectStartToClosestNode = true;
    private bool m_ConnectGoalToClosestNode = true;
    private bool m_StartIsRealStart = true;
    public float[] velocities = null;
    private BoxCollider m_CarCollider;

    //private int m_LookAhead = 3;
    //private float m_TriggerTurningAngle = 20f;

    private bool ShouldIgnoreObstacle(GameObject obj)
    {
        string objectName = obj.name.ToLower();
        return objectName.Contains("gate") ||
               objectName.Contains("start");
    }

    private void DrawBounds(Bounds bounds, Color color, float delay)
    {
        Vector3 v3FrontTopLeft = m_MapManager.grid.LocalToWorld(new Vector3(bounds.min.x, bounds.max.y, bounds.min.z));
        Vector3 v3FrontTopRight = m_MapManager.grid.LocalToWorld(new Vector3(bounds.max.x, bounds.max.y, bounds.min.z));
        Vector3 v3FrontBottomLeft = m_MapManager.grid.LocalToWorld(new Vector3(bounds.min.x, bounds.min.y, bounds.min.z));
        Vector3 v3FrontBottomRight = m_MapManager.grid.LocalToWorld(new Vector3(bounds.max.x, bounds.min.y, bounds.min.z));
        Vector3 v3BackTopLeft = m_MapManager.grid.LocalToWorld(new Vector3(bounds.min.x, bounds.max.y, bounds.max.z));
        Vector3 v3BackTopRight = m_MapManager.grid.LocalToWorld(new Vector3(bounds.max.x, bounds.max.y, bounds.max.z));
        Vector3 v3BackBottomLeft = m_MapManager.grid.LocalToWorld(new Vector3(bounds.min.x, bounds.min.y, bounds.max.z));
        Vector3 v3BackBottomRight = m_MapManager.grid.LocalToWorld(new Vector3(bounds.max.x, bounds.min.y, bounds.max.z));


        Debug.DrawLine(v3FrontTopLeft, v3FrontTopRight, color, delay);
        Debug.DrawLine(v3FrontTopRight, v3FrontBottomRight, color, delay);
        Debug.DrawLine(v3FrontBottomRight, v3FrontBottomLeft, color, delay);
        Debug.DrawLine(v3FrontBottomLeft, v3FrontTopLeft, color, delay);

        Debug.DrawLine(v3BackTopLeft, v3BackTopRight, color, delay);
        Debug.DrawLine(v3BackTopRight, v3BackBottomRight, color, delay);
        Debug.DrawLine(v3BackBottomRight, v3BackBottomLeft, color, delay);
        Debug.DrawLine(v3BackBottomLeft, v3BackTopLeft, color, delay);

        Debug.DrawLine(v3FrontTopLeft, v3BackTopLeft, color, delay);
        Debug.DrawLine(v3FrontTopRight, v3BackTopRight, color, delay);
        Debug.DrawLine(v3FrontBottomRight, v3BackBottomRight, color, delay);
        Debug.DrawLine(v3FrontBottomLeft, v3BackBottomLeft, color, delay);
    }


    private void InitializeGraph()
    {
        m_Graph = new Dictionary<Vector2, Astar_Node>();

        float girdSizeX = m_MapManager.grid.cellSize.x;
        float girdSizeY = m_MapManager.grid.cellSize.y;
        float girdSizeZ = m_MapManager.grid.cellSize.z;

        // Add all the free Astar_Nodes to the graph

        foreach (var posThreeDimCell in m_ObstacleMap.cellBounds.allPositionsWithin)
        {
            float gridSizeX = m_MapManager.grid.cellSize.x;
            float gridSizeZ = m_MapManager.grid.cellSize.y;
            ObstacleMap.Traversability status = m_ObstacleMap.IsCellTraversable(new Vector2Int(posThreeDimCell.x, posThreeDimCell.y));

            if (status != ObstacleMap.Traversability.Blocked)
            {
                Vector3 cellCenterLocal = new Vector3(
                    posThreeDimCell.x * gridSizeX + gridSizeX / 2f,
                    0f,
                    posThreeDimCell.y * gridSizeZ + gridSizeZ / 2f
                ); List<GameObject> objectsInCell = m_ObstacleMap.gameGameObjectsPerCell[new Vector2Int((int)posThreeDimCell.x, (int)posThreeDimCell.y)];

                bool isCenterFree = true;
                if (status == ObstacleMap.Traversability.Partial)
                {
                    foreach (GameObject obj in objectsInCell)
                    {
                        // Convert the world bounds of the object to local bounds
                        Bounds worldBounds = obj.GetComponent<Renderer>().bounds;
                        Bounds localBounds = new Bounds(
                            m_ObstacleMap.mapGrid.WorldToLocal(worldBounds.center),
                            m_ObstacleMap.mapGrid.WorldToLocal(worldBounds.size)
                        );

                        if (localBounds.Contains(cellCenterLocal))
                        {
                            isCenterFree = false;
                            break;
                        }
                    }
                }

                if (isCenterFree)
                {
                    Vector2 gridPos = Astar_Node.RoundVector2(new Vector2(cellCenterLocal.x, cellCenterLocal.z));

                    if (!m_Graph.ContainsKey(gridPos))
                    {
                        Astar_Node Astar_Node = new Astar_Node(gridPos);
                        m_Graph.Add(gridPos, Astar_Node);
                    }
                }
            }
        }


        if (!m_Graph.ContainsKey(m_StartPosition))
        {
            Astar_Node Astar_Node = new Astar_Node(m_StartPosition);
            m_Graph.Add(m_StartPosition, Astar_Node);
        }
        if (!m_Graph.ContainsKey(m_GoalPosition))
        {
            Astar_Node Astar_Node = new Astar_Node(m_GoalPosition);
            m_Graph.Add(m_GoalPosition, Astar_Node);
        }

        // Remove Astar_Nodes that lead to collisions with the car
#if C_SPACE_OBSTACLE_MAP

        List<GameObject> obstacleObjects = m_ObstacleMap.obstacleObjects;
        // added some new objectnames so the astar path wont be blocked by them      2024.04.10
        foreach (GameObject obj in obstacleObjects)
        {
            if (!ShouldIgnoreObstacle(obj))
            {
                Bounds worldBound = obj.GetComponent<Renderer>().bounds;
                Bounds localBound = new Bounds(
                    m_MapManager.grid.WorldToLocal(worldBound.center),
                    m_MapManager.grid.WorldToLocal(new Vector3(worldBound.size.x + m_Clearance, worldBound.size.y + m_Clearance, worldBound.size.z + m_Clearance))
                );
#if DEBUG_BOUNDS
                DrawBounds(localBound, Color.white, 1500f);
#endif
                for (float x = localBound.min.x; x <= localBound.max.x + girdSizeX; x += girdSizeX)
                {
                    for (float z = localBound.min.z; z <= localBound.max.z + girdSizeX; z += girdSizeZ)
                    {
                        // Debug.DrawLine( mapManager.grid.LocalToWorld(new Vector3(x -halfSize, 0, z + halfSize)), mapManager.grid.LocalToWorld(new Vector3(x+halfSize, 0, z-halfSize)), Color.red, 10000f);
                        // Debug.DrawLine( mapManager.grid.LocalToWorld(new Vector3(x -halfSize, 0, z -halfSize)), mapManager.grid.LocalToWorld(new Vector3(x +halfSize, 0, z +halfSize)), Color.red,10000f);
                        Vector3 pointInside = new Vector3(x, 0, z);
                        Vector3 posLocal = (new Vector3(Mathf.Floor(x / girdSizeX) * girdSizeX + girdSizeX / 2, 0, Mathf.Floor(z / girdSizeZ) * girdSizeZ + girdSizeZ / 2));
                        if (posLocal.x <= localBound.max.x && posLocal.x >= localBound.min.x && posLocal.z <= localBound.max.z && posLocal.z >= localBound.min.z)
                        {
                            Vector2 gridPosS = Astar_Node.RoundVector2(new Vector2(posLocal.x, posLocal.z));
                            // Debug.DrawLine( mapManager.grid.LocalToWorld(new Vector3(posLocal.x -halfSize, 0, posLocal.z + halfSize)), mapManager.grid.LocalToWorld(new Vector3(posLocal.x+halfSize, 0, posLocal.z-halfSize)), Color.blue, 10000f);
                            // Debug.DrawLine( mapManager.grid.LocalToWorld(new Vector3(posLocal.x -halfSize, 0, posLocal.z -halfSize)), mapManager.grid.LocalToWorld(new Vector3(posLocal.x +halfSize, 0, posLocal.z +halfSize)), Color.blue,10000f);

                            if (m_Graph.ContainsKey(gridPosS))
                            {
                                m_Graph.Remove(gridPosS);
                            }
                        }
                    }
                }
            }
        }

#endif


    }

    private bool IsDiagonal(Vector2 dir)
    {
        return Mathf.Abs(dir.x) == Mathf.Abs(dir.y);
    }

    private bool AreIntermediateAstar_NodesPresent(Vector2 start, Vector2 end)
    {
        Vector2 intermediate1 = Astar_Node.RoundVector2(new Vector2(start.x, end.y));
        Vector2 intermediate2 = Astar_Node.RoundVector2(new Vector2(end.x, start.y));
        return m_Graph.ContainsKey(intermediate1) && m_Graph.ContainsKey(intermediate2);
    }

    private bool IsLineOfSightClear(Vector3 start, Vector3 end)
    {
        RaycastHit hit;
        Vector3 direction = end - start;
        float distance = direction.magnitude;

        if (Physics.Raycast(start, direction.normalized, out hit, distance))
        {
            if (m_ObstacleMap.obstacleObjects.Contains(hit.collider.gameObject))
            {
                return false;
            }
        }
        return true;
    }


    private Astar_Node FindClosestAstar_Node(Vector3 point)
    {
        // TODO: use a Vector2 input param
        Astar_Node closestAstar_Node = null;
        Vector2 closestAstar_NodePos = new Vector2(point.x, point.z);
        float minDistance = float.MaxValue;
        float distance = float.MaxValue;

        foreach (var Astar_Node in m_Graph.Values)
        {
            distance = Vector2.Distance(closestAstar_NodePos, Astar_Node.GridPosition);
            if (distance < minDistance && distance != 0)
            {
                minDistance = distance;
                closestAstar_Node = Astar_Node;
            }
        }
        return closestAstar_Node;
    }
    private Astar_Node FindClosestAstar_NodeInDirection(
    Vector3 point,
    Vector3 target,
    float maxForwardAngleDegrees = 30f)
    {
        Astar_Node closestAstar_Node = null;
        Vector2 point2 = new Vector2(point.x, point.z);
        Vector2 target2 = new Vector2(target.x, target.z);
        Vector2 wantedDirection = (target2 - point2).normalized;

        float minDistance = float.MaxValue;
        float minDot = Mathf.Cos(maxForwardAngleDegrees * Mathf.Deg2Rad);

        foreach (var Astar_Node in m_Graph.Values)
        {
            Vector2 toNode = Astar_Node.GridPosition - point2;

            if (toNode.magnitude == 0)
            {
                continue;
            }

            if (Vector2.Dot(toNode.normalized, wantedDirection) < minDot)
            {
                continue;
            }

            float distance = Vector2.Distance(point2, Astar_Node.GridPosition);
            if (distance < minDistance)
            {
                minDistance = distance;
                closestAstar_Node = Astar_Node;
            }
        }

        return closestAstar_Node;
    }

    private void ConnectToClosestAstar_Nodes()
    {

        var start = new Vector3(m_StartPosition.x, 0, m_StartPosition.y);
        var goal = new Vector3(m_GoalPosition.x, 0, m_GoalPosition.y);

        if (m_ConnectStartToClosestNode)
        {
            Astar_Node closestAstar_NodeToStart = FindClosestAstar_Node(start);
            if (closestAstar_NodeToStart != null)
            {
                Vector3 closestAstar_NodeWorldPos = m_MapManager.grid.LocalToWorld(new Vector3(closestAstar_NodeToStart.GridPosition.x, 0, closestAstar_NodeToStart.GridPosition.y));
                Vector3 startWorldPos = m_MapManager.grid.LocalToWorld(new Vector3(start.x, 0, start.z));

                Vector2 startGridPos = new Vector2(start.x, start.z);
                Vector2 closeStartGridPos = new Vector2(closestAstar_NodeToStart.GridPosition.x, closestAstar_NodeToStart.GridPosition.y);
                if (!m_Graph.ContainsKey(startGridPos))
                {
                    m_Graph.Add(startGridPos, new Astar_Node(startGridPos));
                }
                Astar_Node startAstar_Node = m_Graph[startGridPos];
                startAstar_Node.Neighbors.Add(m_Graph[closeStartGridPos]);

                Debug.DrawLine(startWorldPos, closestAstar_NodeWorldPos, Color.black, 10000f);
            }
        }

        if (m_ConnectGoalToClosestNode)
        {
            Astar_Node closestAstar_NodeToGoal = FindClosestAstar_Node(goal);
            if (closestAstar_NodeToGoal != null)
            {
                Vector3 closestAstar_NodeWorldPosG = m_MapManager.grid.LocalToWorld(new Vector3(closestAstar_NodeToGoal.GridPosition.x, 0, closestAstar_NodeToGoal.GridPosition.y));
                Vector3 goalWorldPos = m_MapManager.grid.LocalToWorld(new Vector3(goal.x, 0, goal.z));

                Vector2 goalGridPos = new Vector2(goal.x, goal.z);
                Vector2 closeGoalGridPos = new Vector2(closestAstar_NodeToGoal.GridPosition.x, closestAstar_NodeToGoal.GridPosition.y);
                if (!m_Graph.ContainsKey(goalGridPos))
                {
                    m_Graph.Add(goalGridPos, new Astar_Node(goalGridPos));
                }
                Astar_Node goalAstar_Node = m_Graph[goalGridPos];
                goalAstar_Node.Neighbors.Add(m_Graph[closeGoalGridPos]);

                Debug.DrawLine(goalWorldPos, closestAstar_NodeWorldPosG, Color.black, 10000f);
            }
        }

    }


    private void ConnectAstar_Nodes()
    {

        float gridSizeX = m_MapManager.grid.cellSize.x;
        float gridSizeZ = m_MapManager.grid.cellSize.y;
        Vector2[] directions = {
    new Vector2(gridSizeX, 0),
    new Vector2(-gridSizeX, 0),
    new Vector2(0, gridSizeZ),
    new Vector2(0, -gridSizeZ),
    new Vector2(gridSizeX, gridSizeZ),
    new Vector2(-gridSizeX, gridSizeZ),
    new Vector2(-gridSizeX, -gridSizeZ),
    new Vector2(gridSizeX, -gridSizeZ)
};
        int edgeCount = 0;
        foreach (var grap in m_Graph)
        {

            // key is the current Astar_Node's Vector2 position, same as Astar_Node.gridPosition
            Vector2 key = grap.Key;
            Astar_Node Astar_Node = grap.Value;
            Dictionary<Vector2, Astar_Node> graphRef = m_Graph;
            // current Astar_Node's World position
            Vector3 Astar_NodeWorldPos = m_MapManager.grid.LocalToWorld(new Vector3(key.x, 0, key.y));

            foreach (var dir in directions)
            {
                Vector2 neighborPos = key + dir;
                Vector2 neighborPos_round = Astar_Node.RoundVector2(neighborPos);


                if (m_Graph.ContainsKey(neighborPos_round))
                {
                    Vector3 neighborLocalPos_V3 = new Vector3(neighborPos_round.x, 0, neighborPos_round.y);
                    Vector3 neighborWorldPos = m_MapManager.grid.LocalToWorld(neighborLocalPos_V3);
                    // Perform a raycast to check if the line of sight is clear
                    if (IsLineOfSightClear(Astar_NodeWorldPos, neighborWorldPos))
                    {
                        if ((IsDiagonal(dir) ? AreIntermediateAstar_NodesPresent(key, neighborPos) : true))
                        {
                            //Debug.DrawLine(Astar_NodeWorldPos, neighborWorldPos, Color.green, 70000f);
                            Astar_Node.Neighbors.Add(m_Graph[neighborPos_round]);
                            edgeCount++;
                        }
                    }
                }
            }
        }
        //Debug.Log("A* edge count = " + edgeCount);
        ConnectToClosestAstar_Nodes();
    }

    private float Heuristic(Astar_Node current, Astar_Node goal)
    {
        float cost = Vector2.Distance(current.GridPosition, goal.GridPosition);
        return cost;
    }

    private IEnumerable<State> GenerateSuccessorStates(State currentState)
    {
        //TODO - make it go towards food
        var successors = new List<State>();
        foreach (var neighbor in currentState.CurrentAstar_Node.Neighbors)
        {

            float newCost = currentState.Cost + Astar_Node.Distance(currentState.CurrentAstar_Node, neighbor);
            successors.Add(new State(neighbor, newCost, currentState));

        }
        return successors;
    }

    private List<Astar_Node> AStarSearch()
    {

        if (!m_Initialized)
        {
            Debug.Log("A* was not initialized!");
            return null;
        }

        // Debug.Log("**********  A*  ********************");

        StatePriorityQueue openSet = new StatePriorityQueue();
        HashSet<Astar_Node> closedSet = new HashSet<Astar_Node>();
        Vector3 start = new Vector3(m_StartPosition.x, 0, m_StartPosition.y);
        Vector3 goal = new Vector3(m_GoalPosition.x, 0, m_GoalPosition.y);
        Astar_Node startAstar_Node = m_StartIsRealStart
            ? FindClosestAstar_Node(start)
            : FindClosestAstar_NodeInDirection(start, goal, 45f);
        ;
        if (startAstar_Node == null)
        {
            startAstar_Node = FindClosestAstar_Node(start);
        }
        Astar_Node goalAstar_Node = FindClosestAstar_Node(goal);
        if (startAstar_Node == null || goalAstar_Node == null)
        {
            Debug.LogError("A* could not find a valid start or goal node.");
            return new List<Astar_Node>();
        }
        State startState = new State(startAstar_Node, 0, null);
        startState.TotalEstimate = startState.Cost + Heuristic(startAstar_Node, goalAstar_Node);
        openSet.Add(startState);
        State currentState = null;
        State goalState = null;
        while (openSet.Count > 0)
        {
            currentState = openSet.Pop();

            if (currentState.CurrentAstar_Node == goalAstar_Node)
            {
                goalState = currentState;
                break;
            }

            if (closedSet.Contains(currentState.CurrentAstar_Node)) continue;
            closedSet.Add(currentState.CurrentAstar_Node);

            foreach (var nextState in GenerateSuccessorStates(currentState))
            {
                nextState.TotalEstimate = nextState.Cost + Heuristic(nextState.CurrentAstar_Node, goalAstar_Node);
                if (!closedSet.Contains(nextState.CurrentAstar_Node))
                {
                    openSet.Add(nextState);
                }
            }
        }

        List<Astar_Node> path = new List<Astar_Node>();
        while (goalState != null)
        {
            path.Add(goalState.CurrentAstar_Node);
            goalState = goalState.Parent;
        }

        path.Reverse();
        // Debug.Log("Path Length: " + path.Count);
        return path;

    }

    public List<Vector3> AStarRun()
    {


        m_Path = AStarSearch();

        List<Vector3> pathVector3 = new List<Vector3>();

        for (int i = 0; i < m_Path.Count - 1; i++)
        {
            Vector3 fromPos = new Vector3(m_Path[i].GridPosition.x, 0, m_Path[i].GridPosition.y);
            Vector3 toPos = new Vector3(m_Path[i + 1].GridPosition.x, 0, m_Path[i + 1].GridPosition.y);
            Vector3 worldPos = fromPos;
            pathVector3.Add(worldPos);
        }
        pathVector3.Add(new Vector3(m_GoalPosition.x, 0, m_GoalPosition.y));

        var pathPostProcessed = AStarPost(pathVector3);
        pathPostProcessed = InterpolatePath(pathPostProcessed, 10);
        // pathPostProcessed = CreateSmoothedPath(pathPostProcessed);
        return pathPostProcessed;
    }

    private bool IsLineCrossingObjectBounds(Vector3 start, Vector3 end)
    {


        var allObjects = m_ObstacleMap.obstacleObjects;
        var line = new Ray(start, end - start);
        float lineLength = Vector3.Distance(start, end);

        foreach (var obj in allObjects)
        {
            if (!ShouldIgnoreObstacle(obj))
            {
                Bounds worldBound = obj.GetComponent<Renderer>().bounds;
                Bounds localBound = new Bounds(
                    m_MapManager.grid.WorldToLocal(worldBound.center),
                    m_MapManager.grid.WorldToLocal(new Vector3(worldBound.size.x + 3f, worldBound.size.y + 3f, worldBound.size.z + 3f))
                );

                if (obj.GetComponent<Collider>() != null)
                {
                    if (localBound.IntersectRay(line, out float distance))
                    {
                        if (distance <= lineLength)
                        {
                            return true; // Line intersects with the object's bounds
                        }
                    }
                }
            }
        }

        return false; // No intersection with any object's bounds
    }

    private List<Vector3> AStarPost(List<Vector3> myPath)
    {
        int k = 0;
        List<Vector3> t = new List<Vector3>();
        t.Add(myPath[0]);
        for (int i = 1; i < myPath.Count - 1; i++)
        {
            if (IsLineCrossingObjectBounds(t[k], myPath[i + 1]))
            {
                k++;
                t.Add(myPath[i]);
            }
        }
        t.Add(myPath[^1]);
        return t;
    }

    public float[] GenerateVelocityVector(float constantVelocity)
    {
        velocities = new float[m_Path.Count];
        for (int i = 0; i < m_Path.Count; i++)
        {
            velocities[i] = constantVelocity;
        }

        return velocities;
    }


    // public static List<Vector3> InterpolatePath(List<Vector3> Astar_Nodes, float velocity)
    // {
    //     List<Vector3> path = new List<Vector3>();

    //     for (int i = 0; i < Astar_Nodes.Count - 1; i++)
    //     {
    //         float distance = Vector3.Distance(Astar_Nodes[i], Astar_Nodes[i + 1]);
    //         int pointsBetween = (int)Math.Floor(distance / velocity / Time.fixedDeltaTime);

    //         path.Add(Astar_Nodes[i]);

    //         for (int j = 1; j <= pointsBetween; j++)
    //         {
    //             float t = j / (float)(pointsBetween + 1);
    //             Vector3 interpolatedPoint = Vector3.Lerp(Astar_Nodes[i], Astar_Nodes[i + 1], t);
    //             path.Add(interpolatedPoint);
    //         }
    //     }

    //     path.Add(Astar_Nodes[^1]);

    //     return path;
    // }

    private List<Vector3> InterpolatePath(List<Vector3> nodes, int pointsBetween)
    {
        List<Vector3> path = new List<Vector3>();
        for (int i = 0; i < nodes.Count - 1; i++)
        {
            Vector3 startNode = nodes[i];
            Vector3 endNode = nodes[i + 1];
            float se_dist = Vector3.Distance(m_MapManager.grid.LocalToWorld(startNode), m_MapManager.grid.LocalToWorld(endNode));
            //Debug.Log(se_dist);

            path.Add(startNode);

            for (int j = 1; j <= pointsBetween; j++)
            {
                float t = j / (float)(pointsBetween + 1);
                Vector3 interpolatedPoint = Vector3.Lerp(startNode, endNode, t);

                // Check if the distance to the next node is at least 8 units
                float dist = Vector3.Distance(m_MapManager.grid.LocalToWorld(interpolatedPoint), m_MapManager.grid.LocalToWorld(endNode));
                // if (dist >= 8.5f)
                // {
                //     float x = interpolatedPoint.x;
                //     float z = interpolatedPoint.z;
                //     float halfSize = 0.01f;
                //     Debug.DrawLine(m_MapManager.grid.LocalToWorld(new Vector3(x - halfSize, 0, z + halfSize)), m_MapManager.grid.LocalToWorld(new Vector3(x + halfSize, 0, z - halfSize)), Color.red, 10000f);
                //     Debug.DrawLine(m_MapManager.grid.LocalToWorld(new Vector3(x - halfSize, 0, z - halfSize)), m_MapManager.grid.LocalToWorld(new Vector3(x + halfSize, 0, z + halfSize)), Color.red, 10000f);

                    //     path.Add(interpolatedPoint);

                    // }
                // else
                // {
                //     path.Add(interpolatedPoint);
                // }
                path.Add(interpolatedPoint);
                float x = interpolatedPoint.x;
                float z = interpolatedPoint.z;
                float halfSize = 0.01f;
                Debug.DrawLine(m_MapManager.grid.LocalToWorld(new Vector3(x - halfSize, 0, z + halfSize)), m_MapManager.grid.LocalToWorld(new Vector3(x + halfSize, 0, z - halfSize)), Color.red, 10000f);
                Debug.DrawLine(m_MapManager.grid.LocalToWorld(new Vector3(x - halfSize, 0, z - halfSize)), m_MapManager.grid.LocalToWorld(new Vector3(x + halfSize, 0, z + halfSize)), Color.red, 10000f);

            }

            if (se_dist <= 10f)
            {
                path.Add(Vector3.Lerp(startNode, endNode, 0.5f));
                float x = Vector3.Lerp(startNode, endNode, 0.5f).x;
                float z = Vector3.Lerp(startNode, endNode, 0.5f).z;
                float halfSize = 0.01f;
                Debug.DrawLine(m_MapManager.grid.LocalToWorld(new Vector3(x - halfSize, 0, z + halfSize)), m_MapManager.grid.LocalToWorld(new Vector3(x + halfSize, 0, z - halfSize)), Color.cyan, 10000f);
                Debug.DrawLine(m_MapManager.grid.LocalToWorld(new Vector3(x - halfSize, 0, z - halfSize)), m_MapManager.grid.LocalToWorld(new Vector3(x + halfSize, 0, z + halfSize)), Color.cyan, 10000f);

            }
            // else{
            //     Vector3 max_break = startNode + 0.93f * (endNode - startNode);
            //     path.Add(max_break);
            //     float x = max_break.x;
            //     float z = max_break.z;
            //     float halfSize = 0.01f;
            //     Debug.DrawLine( mapManager.grid.LocalToWorld(new Vector3(x -halfSize, 0, z + halfSize)), mapManager.grid.LocalToWorld(new Vector3(x+halfSize, 0, z-halfSize)), Color.cyan, 10000f);
            //     Debug.DrawLine( mapManager.grid.LocalToWorld(new Vector3(x -halfSize, 0, z -halfSize)), mapManager.grid.LocalToWorld(new Vector3(x +halfSize, 0, z +halfSize)), Color.cyan,10000f);

            // }

        }

        path.Add(nodes[nodes.Count - 1]); // Add the last node

        return path;
    }

    public AStar(MapManager mapManager, ObstacleMap obstacleMap, Vector2 startPosition, Vector2 goalPosition, bool connectStartToClosestNode = true, bool connectGoalToClosestNode = true, bool startIsRealStart = true,
    BoxCollider carCollider = null)
    {
        m_Initialized = true;
        m_StartPosition = startPosition;
        m_GoalPosition = goalPosition;
        m_MapManager = mapManager;
        m_ObstacleMap = obstacleMap;
        m_ConnectStartToClosestNode = connectStartToClosestNode;
        m_ConnectGoalToClosestNode = connectGoalToClosestNode;
        m_StartIsRealStart = startIsRealStart;
        m_CarCollider = carCollider;
        InitializeGraph();
        //Debug.Log("Connecting A* nodes. Graph count = " + m_Graph.Count);
        ConnectAstar_Nodes();

        //Debug.Log("AStar car collider = " + carCollider);
    }

}
