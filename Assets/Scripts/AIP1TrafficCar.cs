using System.Collections.Generic;
using UnityEngine;
using Imported.StandardAssets.Vehicles.Car.Scripts;
using Scripts.Map;
using Scripts.Game;
using System.Linq;
using UnityEditor.Experimental.GraphView;
using UnityEngine.Rendering;
using System;

[RequireComponent(typeof(CarController))]
public class AIP1TrafficCar : MonoBehaviour
{
    private CarController m_Car; // the car controller we want to use
    private Rigidbody my_rigidbody;

    private GameObject[] m_OtherCars;
    private GameObject[] obstacleObjects;

    public int carNumber;

    private LineOfSightGoal m_CurrentGoal;
    public Vector3 target_velocity;
    List<Vector3> fullPath = new List<Vector3>();
    private Vector3 Old_targetPos;

    float next_taget_index = 8f;


    private Vector3 targetPos;

    private float k_p = 5f;
    private float k_d = 0.5f;

    private BoxCollider carCollider;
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
        m_Car = GetComponent<CarController>();
        my_rigidbody = GetComponent<Rigidbody>();
        // update list of cars
        m_OtherCars = GameObject.FindGameObjectsWithTag("Player");
        carCollider = gameObject.transform
                    .Find("Colliders/ColliderBottom")
                    .gameObject
                    .GetComponent<BoxCollider>();

        mapManager = FindObjectOfType<MapManager>();
        // get the obstacle map
        ObstacleMapManager m_ObstacleMapManager = FindObjectOfType<ObstacleMapManager>();
        ObstacleMap obstacleMap = m_ObstacleMapManager.ObstacleMap;
        obstacleObjects = obstacleMap.obstacleObjects.ToArray();


        // initialize RVO
        velocityObstacle = new VelocityObstacle();
        velocityObstacle.maxSpeed = 15f; // match your observed car speed
        velocityObstacle.neighbourRadius = 70f;
        velocityObstacle.pathWeight = 0.2f;
        velocityObstacle.agentRadius = 6f;
        velocityObstacle.obstacleRadius = 6f;
        velocityObstacle.timeHorizon = 5f;
        velocityObstacle.availableVelocitiesDebug = true;

        // find the index of this car
        for (int i = 0; i < m_OtherCars.Length; i++)
        {
            // if this is the current game object, skip
            if (m_OtherCars[i] == gameObject)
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
                carCollider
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
        Old_targetPos = targetPos;

    }

    private void FixedUpdate()
    {
        // if this vehicle is done, stop
        if (m_CurrentGoal.IsAchieved())
        {
            // get steering and acceleration to move car
            float accelerationStop = Vector3.Dot(k_d * -my_rigidbody.velocity, transform.forward);
            m_Car.Move(0f, accelerationStop, accelerationStop, 1000f);
            return;
        }

        Vector3 carPos_World = transform.position;
        Vector3 target_position1 = mapManager.grid.LocalToWorld(fullPath[targetIndex]);

        // if (Vector3.Distance(carPos_World, target_position1) < next_taget_index)
        // {
        //     if (targetIndex < fullPath.Count - 1)
        //     {
        //         targetIndex += 1;
        //         Old_targetPos = targetPos;
        //     }
        // }

        while (targetIndex < fullPath.Count - 1)
        {
            Vector3 targetWorld = mapManager.grid.LocalToWorld(fullPath[targetIndex]);
            bool closeEnough = Vector3.Distance(carPos_World, targetWorld) < next_taget_index;
            bool passedTarget = HasPassedTargetIndex(carPos_World);

            if (!closeEnough && !passedTarget)
            {
                break;
            }

            targetIndex++;
        }

        Vector3 targetPos_local = fullPath[targetIndex];
        targetPos = mapManager.grid.LocalToWorld(targetPos_local);
        Debug.DrawLine(carPos_World, targetPos, Color.yellow);

        Vector3 preferredVelocity = targetPos - carPos_World;

        if (preferredVelocity.magnitude > velocityObstacle.maxSpeed)
        {
            preferredVelocity = preferredVelocity.normalized * velocityObstacle.maxSpeed;
        }

        Rigidbody[] carNeighbours = velocityObstacle.GetNeighboursInRadius(
            gameObject,
            m_OtherCars,
            velocityObstacle.neighbourRadius
        );

        //     GameObject[] obstacleNeighbours = velocityObstacle.GetObstaclesInRadius(
        // transform,
        // obstacleObjects,
        // velocityObstacle.neighbourRadius);
        GameObject[] obstacleNeighbours = new GameObject[0];

        safeVelocity = velocityObstacle.RVOUpdate(
            transform,
            my_rigidbody.velocity,
            transform.position,
            preferredVelocity,
            carNeighbours,
            obstacleNeighbours
        );
        target_velocity = safeVelocity;


        Vector3 position_error = targetPos - carPos_World;
        Vector3 velocity_error = safeVelocity - my_rigidbody.velocity;

        Vector3 desired_acceleration =
            0.05f * position_error +
            2.0f * velocity_error;

        float steering = Vector3.Dot(desired_acceleration, transform.right);
        float acceleration = Vector3.Dot(desired_acceleration, transform.forward);
        acceleration = Mathf.Clamp(acceleration, -1f, 1f);
        float Velo_direction = Vector3.Dot(my_rigidbody.velocity.normalized, transform.forward);

        steering = Mathf.Clamp(steering, -1f, 1f);
        if (HandleStuckRecovery(steering, acceleration, false))
        {
            return;
        }
        // car moving backward, PD wants backward acc

        else if (acceleration < 0 && Velo_direction < 0)
        {
            m_Car.Move(-steering, 0, acceleration, 0f);
        }
        // car moving backward, PD wants forward acc
        else if (acceleration > 0 && Velo_direction < 0)
        {
            m_Car.Move(-steering, acceleration, 0, 0);
        }
        else
        {
            m_Car.Move(steering, acceleration, acceleration, 0f);
        }
        // if (vehicleDebug)
        // {
        //     // debug showing
        //     // red: desired velocity
        //     // blue: current velocity
        //     // black: desired acceleration
        //     Debug.DrawLine(transform.position + 3.0f * Vector3.up, transform.position + my_rigidbody.velocity + 3.0f * Vector3.up, Color.blue);
        //     Debug.DrawLine(transform.position + 3.0f * Vector3.up, transform.position + desired_acceleration + 3.0f * Vector3.up, Color.black);
        //     Debug.DrawLine(transform.position + 3.0f * Vector3.up, transform.position + target_velocity + 3.0f * Vector3.up, Color.red);  // note we are adding a buffer on the y-direction so it appears above the vehicle
        // }
    }



    private bool HandleStuckRecovery(float steering, float acceleration, bool shouldStopAtGate)
    {
        if (shouldStopAtGate || m_CurrentGoal.IsAchieved())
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
            Color stuckColor = new Color(1f, 0.1f, 0f);

            Debug.DrawLine(p - transform.right * s, p + transform.right * s, stuckColor);
            Debug.DrawLine(p - transform.forward * s, p + transform.forward * s, stuckColor);

            m_Car.Move(-steering, reverseAcceleration, reverseAcceleration, 0f);
            return true;
        }

        //bool tryingToMove = Mathf.Abs(acceleration) > 0.3f;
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
            m_Car.Move(-steering, reverseAcceleration, reverseAcceleration, 0f);
            return true;
        }

        return false;
    }

    public bool HasReachedGoal()
    {
        return m_CurrentGoal != null && m_CurrentGoal.IsAchieved();
    }
    private bool HasPassedTargetIndex(Vector3 carPosWorld)
    {
        if (targetIndex >= fullPath.Count - 1)
        {
            return false;
        }

        Vector3 currentTarget = mapManager.grid.LocalToWorld(fullPath[targetIndex]);
        Vector3 nextTarget = mapManager.grid.LocalToWorld(fullPath[targetIndex + 1]);

        Vector3 segment = nextTarget - currentTarget;
        Vector3 fromTargetToCar = carPosWorld - currentTarget;

        return Vector3.Dot(fromTargetToCar, segment) > 0f;
    }

}