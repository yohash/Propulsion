using Unity.Entities;
using Unity.Mathematics;
using Yohash.Propulsion.Core;

namespace Yohash.Propulsion.Entities
{
  /// <summary>
  /// Bakes <see cref="PdBody2DAuthoring"/>. Controllers are baked <b>at rest</b>
  /// (<c>AtRest</c>): on the body's first physics step they take their targets from the body
  /// itself, its centre of mass and angle, so the body holds exactly where it was placed, whatever
  /// its shapes. (There is no physics body at bake time to read the centre of mass from.)
  ///
  /// The baked target fields hold the GameObject's position and Z rotation, for reading in the
  /// Entities inspector before play; the first step replaces them.
  /// </summary>
  public class PdBody2DBaker : Baker<PdBody2DAuthoring>
  {
    public override void Bake(PdBody2DAuthoring authoring)
    {
      var entity = GetEntity(TransformUsageFlags.Dynamic);
      var transform = authoring.transform;
      float2 position = new float2(transform.position.x, transform.position.y);
      float angle = MotionMath.WrapAngle(math.radians(transform.eulerAngles.z));

      if (authoring.ControlPosition) {
        var controller = PdPosition2D.AtRest(
          new StablePdSettings(authoring.PositionFrequency, authoring.PositionDamping),
          authoring.CompensateGravity
        );
        controller.MaxForce = authoring.MaxForce;
        controller.TargetPosition = position;   // informational until the first step
        AddComponent(entity, controller);
        if (authoring.DerivePositionTargetVelocity) {
          AddComponent(entity, new PdPositionHistory2D());
        }
      }

      if (authoring.ControlRotation) {
        var controller = PdRotation2D.AtRest(
          new StablePdSettings(authoring.RotationFrequency, authoring.RotationDamping)
        );
        controller.MaxTorque = authoring.MaxTorque;
        controller.TargetAngle = angle;   // informational until the first step
        AddComponent(entity, controller);
        if (authoring.DeriveRotationTargetVelocity) {
          AddComponent(entity, new PdRotationHistory2D());
        }
      }
    }
  }
}
