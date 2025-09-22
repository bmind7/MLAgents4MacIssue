using UnityEngine;
using Unity.MLAgents;
using Unity.MLAgents.Sensors;
using Unity.MLAgents.Actuators;
using Unity.MLAgents.Policies;

[RequireComponent(typeof(BehaviorParameters))]
[RequireComponent(typeof(DecisionRequester))]
[RequireComponent(typeof(Rigidbody))]
public class PlatformAgent : Agent
{
    //------------------------------------------------------------------
    [Header("Scene References")]
    [Tooltip("The ball to track and reset when out of bounds.")]
    [SerializeField] private Transform ball;

    [Header("Episode Settings")]
    [Tooltip("If the ball is further than this distance from the platform center, the episode ends.")]
    [SerializeField] private float resetDistance = 1f;

    [Header("Control Settings")]
    [Tooltip("Maximum absolute tilt in degrees applied from actions (-1..1 → -max..+max). Expect 2 continuous actions: pitch (X), roll (Z).")]
    [Range(1f, 45f)]
    [SerializeField] private float maxTiltDegrees = 20f;

    private Vector3 platformCenterPosition;

    // Physics rotation control for kinematic Rigidbody
    [Header("Physics Rotation")]
    [Tooltip("Slerp speed (per second) when moving the kinematic Rigidbody towards target tilt.")]
    [SerializeField] private float rotationLerpSpeed = 8f;

    private Rigidbody platformRB;
    private Quaternion targetLocalRotation;
    //------------------------------------------------------------------
    private void Start()
    {
        platformCenterPosition = transform.position;
        platformRB = GetComponent<Rigidbody>();
        if (platformRB != null)
        {
            platformRB.isKinematic = true; // ensure kinematic for MoveRotation control
        }
        targetLocalRotation = transform.localRotation;
    }
    //------------------------------------------------------------------
    public override void CollectObservations(VectorSensor sensor)
    {
        sensor.AddObservation(transform.rotation);

        Vector3 rel = ball.position - platformCenterPosition;
        sensor.AddObservation(rel);
    }
    //------------------------------------------------------------------
    public override void OnActionReceived(ActionBuffers actions)
    {
        var cont = actions.ContinuousActions;
        Vector3 euler = transform.localEulerAngles;
        float damper = 0.1f; // Smoothing factor for gradual tilt changes

        // Convert current Euler components to signed angles (-180..180)
        float currentPitch = Mathf.DeltaAngle(0f, euler.x);
        float currentRoll = Mathf.DeltaAngle(0f, euler.z);

        // Desired signed targets from actions
        float targetPitch = Mathf.Clamp(cont[0], -1f, 1f) * maxTiltDegrees;
        float targetRoll = Mathf.Clamp(cont[1], -1f, 1f) * maxTiltDegrees;

        // Move a fraction of the shortest angular distance toward target
        float pitch = currentPitch + damper * Mathf.DeltaAngle(currentPitch, targetPitch);
        float roll = currentRoll + damper * Mathf.DeltaAngle(currentRoll, targetRoll);

        // Clamp to allowed tilt range
        pitch = Mathf.Clamp(pitch, -maxTiltDegrees, maxTiltDegrees);
        roll = Mathf.Clamp(roll, -maxTiltDegrees, maxTiltDegrees);

        targetLocalRotation = Quaternion.Euler(pitch, euler.y, roll);
    }
    //------------------------------------------------------------------

    public override void Heuristic(in ActionBuffers actionsOut)
    {
        // Optional: provide manual inputs via WSAD/arrow keys for quick testing.
        var continuous = actionsOut.ContinuousActions;
        if (continuous.Length >= 2)
        {
            float x = Input.GetAxis("Vertical"); // pitch
            float z = Input.GetAxis("Horizontal"); // roll
            continuous[0] = x;
            continuous[1] = z;
        }
    }
    //------------------------------------------------------------------
    public override void OnEpisodeBegin()
    {
        // Reset ball velocities if it has a Rigidbody
        if (ball.TryGetComponent<Rigidbody>(out var ballRb))
        {
            ballRb.linearVelocity = Vector3.zero;
            ballRb.angularVelocity = Vector3.zero;
        }

        float randPitch = Random.Range(-maxTiltDegrees, maxTiltDegrees);
        float randRoll = Random.Range(-maxTiltDegrees, maxTiltDegrees);
        var startRot = Quaternion.Euler(randPitch, 0, randRoll);
        transform.localRotation = startRot;
        targetLocalRotation = startRot;

        // Place ball at/near the platform center (slightly above to avoid clipping)
        Vector3 offsetUp = Vector3.up * 0.5f;
        ball.position = platformCenterPosition + offsetUp;
    }
    //------------------------------------------------------------------
    private void CheckAndMaybeEndEpisode()
    {
        float dist = Vector3.Distance(ball.position, platformCenterPosition);
        if (dist > Mathf.Max(0.001f, resetDistance))
        {
            EndEpisode();
        }
    }
    //------------------------------------------------------------------
    private void AddProximityReward()
    {
        // Per-step proximity reward: 1 when d<=0.1m, 0 when d>=0.5m, linear in-between
        float d = Vector3.Distance(ball.position, platformCenterPosition);
        float proximityReward = Mathf.InverseLerp(0.5f, 0.1f, d);
        AddReward(proximityReward);
    }
    //------------------------------------------------------------------
    private void UpdateRotation()
    {


        platformRB.MoveRotation(targetLocalRotation);
    }
    //------------------------------------------------------------------
    private void FixedUpdate()
    {
        UpdateRotation();
        AddProximityReward();
        CheckAndMaybeEndEpisode();
    }
    //------------------------------------------------------------------
}
