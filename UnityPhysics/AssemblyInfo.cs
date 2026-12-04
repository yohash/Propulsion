using System.Runtime.CompilerServices;

// the engine tests read and drive bodies through UnityPhysicsState, the same conversions the systems use
[assembly: InternalsVisibleTo("yohash.propulsion.entities.tests.unityphysics")]
