using UnityEngine;

namespace Rover.Vehicle
{
    /// <summary>
    /// Tire friction for one wheel. PhysX handles the normal contact (wheel colliders are frictionless); this applies
    /// isotropic elasto-plastic ("bristle") friction: the tread at the contact is a stiff tangential spring whose
    /// deflection integrates the slip velocity. While the spring force stays under mu_s * N the tire sticks and holds
    /// its place (a parked rover does not creep down a slope, which a purely velocity-based friction cannot do: it only
    /// removes the slip gravity has already built up in the step). Past mu_s * N the tire slides at mu_d * N against
    /// the slip direction. Isotropic friction is what lets a 4-wheel skid-steer rover with a wheelbase longer than its
    /// track turn: a spinning tire has little lateral grip left. PhysX patch friction treats the two tangent axes
    /// independently, so it cannot skid-turn this rover.
    /// </summary>
    [DisallowMultipleComponent]
    public class WheelGroundContact : MonoBehaviour
    {
        /// <summary>Tread grip multiplier on the ground material's friction.</summary>
        public float Grip = 1.0f;
        /// <summary>Friction when the ground collider has no physics material.</summary>
        public float DefaultMu = 0.7f;
        /// <summary>Mass the tread spring acts on (kg). RoverModel sets it from the rover's mass and yaw inertia.</summary>
        public float EffectiveMass = 2.5f;
        /// <summary>Tread spring natural frequency times the physics step (stiffness = EffectiveMass * (this / dt)^2).
        /// 0.5 keeps the explicit spring stable for the lighter rolling mass of the wheel too.</summary>
        public float StiffnessStep = 0.5f;
        /// <summary>Damping ratio of the tread spring.</summary>
        public float DampingRatio = 0.7f;

        public bool InContact { get; private set; }
        public float NormalForce { get; private set; }
        public Vector3 ContactPoint { get; private set; }
        public Vector3 ContactNormal { get; private set; }
        public Vector3 SlipVelocity { get; private set; }
        public Vector3 FrictionForce { get; private set; }

        ArticulationBody _body;
        Vector3 _bristle;   // tangential tread deflection at the contact (m, world frame)
        float _loadFilt;    // normal load for the friction limit, smoothed over a few steps
        Vector3 _prevLocal, _prevWorld; bool _havePrev;   // last step's contact point, in wheel and world space
        // Accumulated by OnCollisionStay during the last physics step.
        Vector3 _accPoint, _accNormal, _accImpulseVec; float _accImpulse, _accWeight, _accMaxImp; int _accCount;
        Collider _accOther; float _accMuS, _accMuD;
        static readonly ContactPoint[] s_contacts = new ContactPoint[16];

        void Awake() => _body = GetComponent<ArticulationBody>();

        void OnCollisionStay(Collision c) => Accumulate(c);
        void OnCollisionEnter(Collision c) => Accumulate(c);

        void Accumulate(Collision c)
        {
            if (c.collider == null || c.collider.attachedArticulationBody != null && c.collider.attachedArticulationBody.transform.root == transform.root) return;
            int n = c.GetContacts(s_contacts);
            if (n == 0) return;
            float imp = c.impulse.magnitude;
            if (imp <= 1e-6f) return; // touching without load
            Vector3 p = Vector3.zero, nrm = Vector3.zero;
            for (int i = 0; i < n; i++) { p += s_contacts[i].point; nrm += s_contacts[i].normal; }
            p /= n;
            _accPoint += p * imp;
            _accNormal += nrm.normalized * imp;
            _accImpulseVec += c.impulse;
            _accImpulse += imp;
            _accWeight += imp;
            _accCount++;
            // Friction coefficient and reaction body come from the dominant (largest impulse) contact.
            if (imp > _accMaxImp)
            {
                var pm = c.collider.sharedMaterial;
                _accMaxImp = imp; _accOther = c.collider;
                _accMuS = pm != null ? pm.staticFriction : DefaultMu;
                _accMuD = pm != null ? pm.dynamicFriction : DefaultMu;
            }
        }

        void FixedUpdate()
        {
            float dt = Time.fixedDeltaTime;
            InContact = _accCount > 0 && _accImpulse > 1e-5f;
            if (!InContact || _body == null)
            {
                NormalForce = 0; FrictionForce = Vector3.zero; SlipVelocity = Vector3.zero; _bristle = Vector3.zero; _loadFilt = 0;
                _havePrev = false;
                Clear();
                return;
            }
            ContactPoint = _accPoint / _accWeight;
            ContactNormal = _accNormal.normalized;
            if (Vector3.Dot(ContactNormal, transform.position - ContactPoint) < 0) ContactNormal = -ContactNormal;
            // impulse = N * dt (the wheel material is frictionless, so the impulse is all normal). Project the summed
            // impulse vector on the mean normal so contacts with different normals are not over-counted.
            NormalForce = Mathf.Max(0f, Mathf.Abs(Vector3.Dot(_accImpulseVec, ContactNormal))) / dt;

            // Slip = how far the tread point that touched the ground last step actually moved. The body velocity
            // PhysX reports leaves out its position corrections, so integrating it shows a steady phantom slip
            // (about 0.5 mm/s per wheel at rest) that winds the tread springs up until the parked rover creeps.
            var otherRb = _accOther != null ? _accOther.attachedRigidbody : null;
            Vector3 v = _havePrev ? (transform.TransformPoint(_prevLocal) - _prevWorld) / dt : _body.GetPointVelocity(ContactPoint);
            if (otherRb != null) v -= otherRb.GetPointVelocity(ContactPoint);
            _prevLocal = transform.InverseTransformPoint(ContactPoint); _prevWorld = ContactPoint; _havePrev = true;
            Vector3 vt = v - Vector3.Dot(v, ContactNormal) * ContactNormal;
            SlipVelocity = vt;
            float slip = vt.magnitude;
            float k = EffectiveMass * (StiffnessStep / dt) * (StiffnessStep / dt);
            float c = 2f * DampingRatio * Mathf.Sqrt(k * EffectiveMass);
            // Deflection stays in the current contact plane; it grows with the slip of the tread over the ground.
            _bristle -= Vector3.Dot(_bristle, ContactNormal) * ContactNormal;
            _bristle += vt * dt;
            // Damping never removes more than the slip of one step (explicit-step stability).
            Vector3 fDamp = -vt * Mathf.Min(c, EffectiveMass / dt);
            Vector3 f = -k * _bristle + fDamp;
            // PhysX contact impulses jitter step to step (a 90 N wheel can read 55 N for one step); a real contact patch
            // does not unload that fast, so the friction limit uses the load smoothed over ~20 ms.
            _loadFilt = _loadFilt <= 0f ? NormalForce : _loadFilt + (NormalForce - _loadFilt) * Mathf.Min(1f, dt / 0.02f);
            float fStatic = _accMuS * Grip * _loadFilt;
            if (f.magnitude > fStatic)
            {
                // Sliding: kinetic friction at the limit, and the spring relaxes to the deflection that force corresponds
                // to. While the slip is only a few mm/s its direction is solver noise, so the force keeps the tread
                // spring's direction and turns to oppose the slip as it becomes a real slide (5-30 mm/s).
                Vector3 dir = f.normalized;
                if (slip > 1e-4f)
                {
                    Vector3 blend = Vector3.Lerp(dir, -vt / slip, Mathf.InverseLerp(0.005f, 0.03f, slip));
                    dir = blend.sqrMagnitude > 1e-6f ? blend.normalized : -vt / slip;
                }
                f = dir * (_accMuD * Grip * _loadFilt);
                _bristle = -f / k;
            }
            FrictionForce = f;
            _body.AddForceAtPosition(FrictionForce, ContactPoint);
            if (otherRb != null) otherRb.AddForceAtPosition(-FrictionForce * (_accMaxImp / _accImpulse), ContactPoint);
            Clear();
        }

        void Clear() { _accPoint = _accNormal = _accImpulseVec = Vector3.zero; _accImpulse = _accWeight = _accMaxImp = 0; _accCount = 0; _accOther = null; }

        /// <summary>Forget the last contacts (teleport, scenario reload).</summary>
        public void ResetContact() { Clear(); InContact = false; _havePrev = false; NormalForce = _loadFilt = 0; FrictionForce = SlipVelocity = _bristle = Vector3.zero; }
    }
}
