using Unity.Entities;
using Unity.Mathematics;
using Yohash.Propulsion.Core;

namespace Yohash.Propulsion.Entities
{
  /// <summary>
  /// Bakes <see cref="PdBody3DAuthoring"/>. Controllers are baked <b>at rest</b>
  /// (<c>AtRest</c>): on the body's first physics step they take their targets from the body
  /// itself, its centre of mass and orientation, so the body holds exactly where it was placed,
  /// whatever its colliders.
  ///
  /// The baked target fields hold the GameObject's position and rotation, for reading in the
  /// Entities inspector before play; the first step replaces them.
  /// </summary>
  public class PdBody3DBaker : Baker<PdBody3DAuthoring>
  {
    public override void Bake(PdBody3DAuthoring authoring)
    {
      var entity = GetEntity(TransformUsageFlags.Dynamic);
      var transform = authoring.transform;

      if (authoring.ControlPosition) {
        var controller = PdPosition3D.AtRest(
          new StablePdSettings(authoring.PositionFrequency, authoring.PositionDamping),
          authoring.CompensateGravity
        );
        controller.MaxForce = authoring.MaxForce;
        controller.TargetPosition = transform.position;   // informational until the first step
        AddComponent(entity, controller);
        if (authoring.DerivePositionTargetVelocity) {
          AddComponent(entity, new PdPositionHistory3D());
        }
      }

      if (authoring.ControlRotation) {
        var controller = PdRotation3D.AtRest(
          new StablePdSettings(authoring.RotationFrequency, authoring.RotationDamping)
        );
        controller.MaxTorque = authoring.MaxTorque;
        controller.TargetRotation = math.normalizesafe((quaternion)transform.rotation, quaternion.identity);   // informational until the first step
        AddComponent(entity, controller);
        if (authoring.DeriveRotationTargetVelocity) {
          AddComponent(entity, new PdRotationHistory3D());
        }
      }
    }
  }
}
