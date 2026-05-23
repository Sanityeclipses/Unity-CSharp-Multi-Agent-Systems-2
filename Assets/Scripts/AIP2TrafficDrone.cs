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

    private GameObject[] m_OtherDrones;
    private GameObject[] obstacleObjects;

    public int droneNumber;

    private LineOfSightGoal m_CurrentGoal;
    
    List<Vector3> fullPath = new List<Vector3>();
    

    float next_taget_index = 8f;

    private Vector3 targetPos;

    private float k_p = 5f;
    private float k_d = 0.5f;

    private BoxCollider droneCollider;
    private MapManager mapManager;
    private int targetIndex = 0;
    private float stuckTimer = 0f;
    private float reverseTimer = 0f;
    private const float stuckSpeedThreshold = 0.3f;
    private const float stuckTimeThreshold = 2.0f;
    private const float reverseDuration = 2.0f;
    private const float reverseAcceleration = -1.0f;
    private VelocityObstacle velocityObstacle;
    private Vector3 safeVelocity;

    private void Start()
    {
        // get the car controller and rigidbody
        m_Drone = GetComponent<DroneController>();
        my_rigidbody = GetComponent<Rigidbody>();
        droneCollider = transform.GetChild(0).GetChild(1).GetComponent<BoxCollider>();  // get the ColliderBottom

        // update list of drones
        m_OtherDrones = GameObject.FindGameObjectsWithTag("Player");

        mapManager = FindObjectOfType<MapManager>();
        // get the obstacle map

        ObstacleMapManager m_ObstacleMapManager = FindObjectOfType<ObstacleMapManager>();
        ObstacleMap obstacleMap = m_ObstacleMapManager.ObstacleMap;
        obstacleObjects = obstacleMap.obstacleObjects.ToArray();



        // initialize RVO
        velocityObstacle = new VelocityObstacle();
        velocityObstacle.maxSpeed = 20f; // match your observed drone speed
        velocityObstacle.neighbourRadius = 70f;

        // closer to 1 is more aggrassive, better for drones
        velocityObstacle.pathWeight = 0.9f;
        velocityObstacle.agentRadius = 4f;
        velocityObstacle.obstacleRadius = 4f;
        velocityObstacle.timeHorizon = 2f;
        velocityObstacle.availableVelocitiesDebug = true;
        velocityObstacle.candidateFanHalfAngleRadians = MathF.PI;
        //velocityObstacle.angleResolution = 16;
        // false is for drone, true is for car, default is on true
        velocityObstacle.skipCandidateFanEdges = false;

        // find the index of the drones
        for (int i = 0; i < m_OtherDrones.Length; i++)
        {
            if (m_Drone == m_OtherDrones[i].GetComponent<DroneController>())
            {
                droneNumber = i;
            }
            // show drone number----------------------------------------------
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

        // get the start and the goal position, in local coordinations.
        Vector3 startPostion = transform.position;

        m_CurrentGoal = (LineOfSightGoal)FindObjectOfType<GameManagerA2>().vehicleToGoalMapping[gameObject]; // gameObject is not an index, but a key

        Vector3 goalPosition = m_CurrentGoal.targetPosition;

        Vector3 startLocal = mapManager.grid.WorldToLocal(startPostion);
        Vector3 goalLocal = mapManager.grid.WorldToLocal(goalPosition);
        AStar pathPlanner = new AStar(
                mapManager,
                obstacleMap,
                new Vector2(startLocal.x, startLocal.z),
                new Vector2(goalLocal.x, goalLocal.z),
                true,
                true,
                true,
                droneCollider
            );

        fullPath = pathPlanner.AStarRun();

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

    }

    private void FixedUpdate()
    {
        Vector3 brake = Vector3.zero;
        Vector3 horizon = new Vector3(transform.right.x, 0, transform.right.z);
        Vector3 vertical = new Vector3(transform.forward.x, 0, transform.forward.z);
        // if this vehicle is done, stop
        if (m_CurrentGoal.IsAchieved())
        {
            // get acceleration to move
            Vector3 accelerationStop = k_d * -my_rigidbody.velocity;
            m_Drone.Move(accelerationStop.x, accelerationStop.z);
            return;
        }

        Vector3 dronePos_World = transform.position;
        Vector3 target_position1 = mapManager.grid.LocalToWorld(fullPath[targetIndex]);


        if (Vector3.Distance(dronePos_World, target_position1) < next_taget_index)
        {
            if (targetIndex < fullPath.Count - 1)
            {
                targetIndex += 1;
            }
        }
        while (targetIndex < fullPath.Count - 1)
        {
            Vector3 targetWorld = mapManager.grid.LocalToWorld(fullPath[targetIndex]);
            bool closeEnough = Vector3.Distance(dronePos_World, targetWorld) < next_taget_index;
            bool passedTarget = HasPassedTargetIndex(dronePos_World);

            if (!closeEnough && !passedTarget)
            {
                break;
            }
            targetIndex++;
        }

        Vector3 targetPos_local = fullPath[targetIndex];
        targetPos = mapManager.grid.LocalToWorld(targetPos_local);
        Debug.DrawLine(dronePos_World, targetPos, Color.yellow);

        Vector3 preferredVelocity = targetPos - dronePos_World;

        if (preferredVelocity.magnitude > velocityObstacle.maxSpeed)
        {
            preferredVelocity = preferredVelocity.normalized * velocityObstacle.maxSpeed;
        }

        Rigidbody[] droneNeighbours = velocityObstacle.GetNeighboursInRadius(
            gameObject,
            m_OtherDrones,
            velocityObstacle.neighbourRadius
        );

        GameObject[] obstacleNeighbours = new GameObject[0];

        safeVelocity = velocityObstacle.RVOUpdate(
            transform,
            my_rigidbody.velocity,
            transform.position,
            preferredVelocity,
            droneNeighbours,
            obstacleNeighbours
        );
        

        Vector3 position_error = targetPos - dronePos_World;
        Vector3 velocity_error = safeVelocity - my_rigidbody.velocity;

        Vector3 desired_acceleration =
            0.05f * position_error +
            2.0f * velocity_error;


        if (targetIndex > fullPath.Count - 1)
        {
            Debug.Log("arrived");
            desired_acceleration = -my_rigidbody.velocity;
        }

        Vector3 command = desired_acceleration - brake;
        command.y = 0f;
        float h = Vector3.Dot(command, horizon);
        float v = Vector3.Dot(command, vertical);
        h = Mathf.Clamp(h, -15f, 15f);
        v = Mathf.Clamp(v, -15f, 15f);
        m_Drone.Move(h, v);

    }
    private bool HasPassedTargetIndex(Vector3 dronePosWorld)
    {
        if (targetIndex >= fullPath.Count - 1)
        {
            return false;
        }

        Vector3 currentTarget = mapManager.grid.LocalToWorld(fullPath[targetIndex]);
        Vector3 nextTarget = mapManager.grid.LocalToWorld(fullPath[targetIndex + 1]);

        Vector3 segment = nextTarget - currentTarget;
        Vector3 fromTargetToCar = dronePosWorld - currentTarget;

        return Vector3.Dot(fromTargetToCar, segment) > 0f;
    }

}