// SPDX-License-Identifier: MIT
// Writes the trace of the math and geometry functions of the Box3D reference to stdout.
// See README.md for the build and the format.
#include "aabb.h"
#include "body.h"
#include "compound.h"
#include "constraint_graph.h"
#include "contact.h"
#include "dynamic_tree.h"
#include "hull.h"
#include "island.h"
#include "joint.h"
#include "math_internal.h"
#include "manifold.h"
#include "physics_world.h"
#include "recording.h"
#include "shape.h"
#include "solver_set.h"
#include "table.h"

#include "box3d/box3d.h"
#include "box3d/collision.h"

#include <float.h>
#include <inttypes.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#if defined( _WIN32 )
#include <fcntl.h>
#include <io.h>
#endif

static uint32_t s_random = 12345;

// The first case of each function is degenerate: zero vectors and scalars, a
// singular matrix and the identity rotation.
static bool s_degenerate;

static uint32_t randomBits( void )
{
	s_random ^= s_random << 13;
	s_random ^= s_random >> 17;
	s_random ^= s_random << 5;
	return s_random;
}

static float randomRange( float lower, float upper )
{
	return lower + ( upper - lower ) * ( (float)( randomBits() >> 8 ) / 16777216.0f );
}

// One vector in eight holds zeros of both signs, which select the branches
// that a random vector never reaches.
static b3Vec3 randomVector( void )
{
	if ( s_degenerate )
	{
		return b3Vec3_zero;
	}

	static const float scales[] = { 0.001f, 1.0f, 1.0f, 100.0f };
	float s = scales[randomBits() >> 30];
	b3Vec3 v = { randomRange( -s, s ), randomRange( -s, s ), randomRange( -s, s ) };
	uint32_t pick = randomBits() >> 24;
	if ( pick < 32 )
	{
		v.x = ( pick & 1 ) ? ( ( pick & 8 ) ? -0.0f : 0.0f ) : v.x;
		v.y = ( pick & 2 ) ? ( ( pick & 8 ) ? -0.0f : 0.0f ) : v.y;
		v.z = ( pick & 4 ) ? ( ( pick & 16 ) ? -0.0f : 0.0f ) : v.z;
	}
	return v;
}

static b3Vec3 randomUnit( void )
{
	if ( s_degenerate )
	{
		return b3Vec3_axisX;
	}

	for ( ;; )
	{
		b3Vec3 u = b3Normalize( randomVector() );
		if ( b3IsNormalized( u ) )
		{
			return u;
		}
	}
}

static b3Quat randomQuat( void )
{
	if ( s_degenerate )
	{
		return b3Quat_identity;
	}

	b3Quat q = { { randomRange( -1, 1 ), randomRange( -1, 1 ), randomRange( -1, 1 ) }, randomRange( -1, 1 ) };
	return b3NormalizeQuat( q );
}

static int put3( float* out, b3Vec3 v )
{
	out[0] = v.x;
	out[1] = v.y;
	out[2] = v.z;
	return 3;
}

static int put2( float* out, b3Vec2 v )
{
	out[0] = v.x;
	out[1] = v.y;
	return 2;
}

static int put4( float* out, b3Quat q )
{
	put3( out, q.v );
	out[3] = q.s;
	return 4;
}

static int put7( float* out, b3Transform t )
{
	put3( out, t.p );
	put4( out + 3, t.q );
	return 7;
}

static int put9( float* out, b3Matrix3 m )
{
	put3( out, m.cx );
	put3( out + 3, m.cy );
	put3( out + 6, m.cz );
	return 9;
}

static int putPlane( float* out, b3Plane p )
{
	put3( out, p.normal );
	out[3] = p.offset;
	return 4;
}

static int putSegment( float* out, b3SegmentDistanceResult r )
{
	put3( out, r.point1 );
	out[3] = r.fraction1;
	put3( out + 4, r.point2 );
	out[7] = r.fraction2;
	return 8;
}

static int put6( float* out, b3AABB a )
{
	put3( out, a.lowerBound );
	put3( out + 3, a.upperBound );
	return 6;
}

static b3Vec2 get2( const float* f )
{
	return (b3Vec2){ f[0], f[1] };
}

static b3Vec3 get3( const float* f )
{
	return (b3Vec3){ f[0], f[1], f[2] };
}

static b3Quat get4( const float* f )
{
	return (b3Quat){ get3( f ), f[3] };
}

static b3Transform get7( const float* f )
{
	return (b3Transform){ get3( f ), get4( f + 3 ) };
}

static b3Matrix3 get9( const float* f )
{
	return (b3Matrix3){ get3( f ), get3( f + 3 ), get3( f + 6 ) };
}

static b3AABB get6( const float* f )
{
	return (b3AABB){ get3( f ), get3( f + 3 ) };
}

static b3Plane getPlane( const float* f )
{
	return (b3Plane){ get3( f ), f[3] };
}

// Boxes and points on a grid often share a face, which is where the
// comparisons of a box differ.
static b3Vec3 gridPoint( void )
{
	b3Vec3 p;
	p.x = (float)( (int)( randomBits() >> 8 ) % 7 - 3 );
	p.y = (float)( (int)( randomBits() >> 8 ) % 7 - 3 );
	p.z = (float)( (int)( randomBits() >> 8 ) % 7 - 3 );
	return p;
}

static b3AABB makeBox( b3Vec3 a, b3Vec3 b )
{
	return (b3AABB){ b3Min( a, b ), b3Max( a, b ) };
}

static int putMass( float* out, b3MassData m )
{
	out[0] = m.mass;
	put3( out + 1, m.center );
	return 4 + put9( out + 4, m.inertia );
}

static int putCast( float* out, b3CastOutput c )
{
	put3( out, c.normal );
	put3( out + 3, c.point );
	out[6] = c.fraction;
	out[7] = (float)c.hit;
	return 8;
}

static int putPlaneResult( float* out, int count, b3PlaneResult r )
{
	put3( out, r.plane.normal );
	out[3] = r.plane.offset;
	put3( out + 4, r.point );
	out[7] = (float)count;
	return 8;
}

static b3RayCastInput getRay( const float* f )
{
	return (b3RayCastInput){ get3( f ), get3( f + 3 ), f[6] };
}

static b3Sphere getSphere( const float* f )
{
	return (b3Sphere){ get3( f ), f[3] };
}

static b3Capsule getCapsule( const float* f )
{
	return (b3Capsule){ get3( f ), get3( f + 3 ), f[6] };
}

// Aims a ray from a grid point near the point target. The cases cycle through
// zero rays, short rays, rays that stop early and rays that point away.
static int putRay( float* f, int c, b3Vec3 target )
{
	b3Vec3 origin = gridPoint();
	b3Vec3 miss = { randomRange( -1, 1 ), randomRange( -1, 1 ), randomRange( -1, 1 ) };
	b3Vec3 d = b3Sub( b3MulAdd( target, c % 3 ? 1.0f : 0.0f, miss ), origin );
	float scale = c % 16 == 5 ? 0.0f : c % 16 == 6 ? -1.0f : randomRange( 0.5f, 3.0f );
	put3( f, origin );
	put3( f + 3, b3MulSV( scale, d ) );
	f[6] = c % 4 == 3 ? randomRange( 0.0f, 1.0f ) : 1.0f;
	return 7;
}

// Writes 64 bits as four exact floats.
static int putBits( float* out, uint64_t bits )
{
	for ( int i = 0; i < 4; ++i )
	{
		out[i] = (float)( bits >> ( 16 * i ) & 0xffff );
	}
	return 4;
}

static int putFilter( float* out, uint64_t categoryBits, uint64_t maskBits, int last )
{
	putBits( out, categoryBits );
	putBits( out + 4, maskBits );
	out[8] = (float)last;
	return 9;
}

static uint64_t digestWords( uint64_t digest, const void* data, int byteCount )
{
	const uint8_t* bytes = data;
	for ( int i = 0; i < byteCount; ++i )
	{
		digest = ( digest ^ bytes[i] ) * 1099511628211ull;
	}
	return digest;
}

// Writes the numbers of a hull and a digest of its arrays.
static int putHull( float* out, const b3HullData* h )
{
	if ( h == NULL )
	{
		return 1;
	}

	int n = 0;
	out[n++] = (float)h->vertexCount;
	out[n++] = (float)h->edgeCount;
	out[n++] = (float)h->faceCount;
	n += put6( out + n, h->aabb );
	out[n++] = h->surfaceArea;
	out[n++] = h->volume;
	out[n++] = h->innerRadius;
	n += put3( out + n, h->center );
	n += put9( out + n, h->centralInertia );

	uint64_t digest = 14695981039346656037ull;
	digest = digestWords( digest, b3GetHullPoints( h ), h->vertexCount * (int)sizeof( b3Vec3 ) );
	digest = digestWords( digest, b3GetHullPlanes( h ), h->faceCount * (int)sizeof( b3Plane ) );
	digest = digestWords( digest, b3GetHullVertices( h ), h->vertexCount * (int)sizeof( b3HullVertex ) );
	digest = digestWords( digest, b3GetHullEdges( h ), h->edgeCount * (int)sizeof( b3HullHalfEdge ) );
	digest = digestWords( digest, b3GetHullFaces( h ), h->faceCount * (int)sizeof( b3HullFace ) );
	return n + putBits( out + n, digest );
}

// Writes a vertex limit and a cloud of 4 to 50 points. The kinds of cloud
// cover merged faces, duplicates, thin hulls and clouds without a volume.
static int putCloud( float* f, int c )
{
	int count = 4 + (int)( randomBits() >> 8 ) % ( c % 4 ? 22 : 47 );
	f[0] = c % 5 ? (float)B3_MAX_HULL_VERTICES : (float)( 3 + c % 13 );

	for ( int i = 0; i < count; ++i )
	{
		b3Vec3 p = { randomRange( -1, 1 ), randomRange( -1, 1 ), randomRange( -1, 1 ) };
		switch ( c % 9 )
		{
			case 0: p = b3MulSV( 3.0f, p ); break;
			case 1: p = b3Normalize( p ); break;
			case 2: p = gridPoint(); break;
			case 3: p = b3MulSV( 0.02f, b3Normalize( p ) ); break;
			case 4: p = b3Add( p, (b3Vec3){ 100.0f, -200.0f, 50.0f } ); break;
			case 5:
				// On a face or on an edge of a cube.
				p.x = p.x < 0.0f ? -1.0f : 1.0f;
				p.y = i % 2 ? p.y : p.y < 0.0f ? -1.0f : 1.0f;
				break;
			case 6: p.y *= c % 2 ? 0.01f : 0.002f; break;
			case 7: p.z = c % 2 ? 0.5f : p.x + p.y + 1e-5f * p.z; break;
			case 8:
			{
				// On a prism, with points that are almost coplanar.
				b3CosSin cs = b3ComputeCosSin( 0.785398f * (float)( i % 8 ) );
				p = (b3Vec3){ cs.cosine + 1e-5f * p.x, i % 16 < 8 ? 0.0f : 1.0f, cs.sine + 1e-5f * p.z };
				break;
			}
		}
		put3( f + 1 + 3 * i, p );
	}
	return 1 + 3 * count;
}

// The hulls leak. The tool ends at once.
static b3HullData* createCloudHull( const float* f, int count )
{
	return b3CreateHull( (const b3Vec3*)( f + 1 ), ( count - 1 ) / 3, (int)f[0] );
}

// The limit failures of b3CreateHull log to the standard output.
static void ignoreLog( const char* message )
{
	(void)message;
}

// Input kinds: s scalar, p positive scalar, a alpha in [0, 1], r angle,
// 2 vector, v vector, u unit vector, o unit vector that is often opposite to
// the one before it, q rotation, t transform, m matrix, i inertia tensor,
// b box, B box on a grid, g point on a grid.
static int fill( float* in, const char* kinds )
{
	int n = 0;
	for ( const char* k = kinds; *k; ++k )
	{
		switch ( *k )
		{
			case 's': in[n++] = s_degenerate ? 0.0f : randomRange( -10, 10 ); break;
			case 'p': in[n++] = randomRange( 0.01f, 10 ); break;
			case 'a': in[n++] = randomRange( 0, 1 ); break;
			case 'r': in[n++] = randomRange( -30, 30 ); break;
			case '2': n += put2( in + n, s_degenerate ? (b3Vec2){ 0 } : (b3Vec2){ randomRange( -5, 5 ), randomRange( -5, 5 ) } ); break;
			case 'v': n += put3( in + n, randomVector() ); break;
			case 'u': n += put3( in + n, randomUnit() ); break;
			case 'o': n += put3( in + n, randomBits() >> 30 ? randomUnit() : b3Neg( get3( in + n - 3 ) ) ); break;
			case 'q': n += put4( in + n, randomQuat() ); break;
			case 't': n += put7( in + n, (b3Transform){ randomVector(), randomQuat() } ); break;
			case 'm': n += put9( in + n, (b3Matrix3){ randomVector(), randomVector(), randomVector() } ); break;
			case 'b': n += put6( in + n, makeBox( randomVector(), randomVector() ) ); break;
			case 'B': n += put6( in + n, makeBox( gridPoint(), gridPoint() ) ); break;
			case 'g': n += put3( in + n, gridPoint() ); break;
			case 'i':
				n += put9( in + n, b3RotateInertia( randomQuat(), b3MakeDiagonalMatrix( randomRange( 0.01f, 5 ),
																						randomRange( 0.01f, 5 ),
																						randomRange( 0.01f, 5 ) ) ) );
				break;
		}
	}
	return n;
}

// Writes the whole state of a body and of its shapes.
static int putBody( float* out, b3BodyId bodyId )
{
	b3World* world = b3GetWorld( bodyId.world0 );
	b3Body* body = b3GetBodyFullId( world, bodyId );
	b3BodySim* sim = b3GetBodySim( world, body );
	b3BodyState* state = b3GetBodyState( world, body );
	b3BodyState none = { 0 };
	state = state == NULL ? &none : state;

	int n = 0;
	out[n++] = (float)sim->flags;
	out[n++] = (float)body->flags;
	out[n++] = (float)state->flags;
	out[n++] = (float)body->shapeCount;
	out[n++] = body->mass;
	out[n++] = sim->invMass;
	n += put7( out + n, sim->transform );
	n += put3( out + n, sim->localCenter );
	n += put3( out + n, sim->center );
	n += put3( out + n, sim->center0 );
	n += put4( out + n, sim->rotation0 );
	n += put9( out + n, sim->inertia );
	n += put9( out + n, sim->invInertiaLocal );
	n += put9( out + n, sim->invInertiaWorld );
	out[n++] = sim->minExtent;
	n += put3( out + n, sim->maxExtent );
	n += put3( out + n, state->linearVelocity );
	n += put3( out + n, state->angularVelocity );
	n += put3( out + n, state->deltaPosition );
	n += put4( out + n, state->deltaRotation );
	n += put6( out + n, b3Body_ComputeAABB( bodyId ) );

	for ( int id = body->headShapeId; id != B3_NULL_INDEX; id = world->shapes.data[id].nextShapeId )
	{
		b3Shape* shape = world->shapes.data + id;
		out[n++] = (float)shape->id;
		out[n++] = (float)shape->type;
		out[n++] = (float)shape->flags;
		out[n++] = shape->aabbMargin;
		n += put6( out + n, shape->aabb );
		n += put6( out + n, world->fatAABBs.data[id] );
		n += put3( out + n, shape->localCentroid );
	}
	return n;
}

// Writes the fields that link the bodies, the shapes and the solver sets.
static int putLinks( float* out, b3World* world )
{
	int n = 0;
	for ( int i = 0; i < world->bodies.count; ++i )
	{
		b3Body* body = world->bodies.data + i;
		bool used = body->id != B3_NULL_INDEX;
		out[n++] = (float)body->generation;
		out[n++] = (float)body->setIndex;
		out[n++] = (float)body->localIndex;
		out[n++] = used ? (float)body->headShapeId : 0.0f;
		out[n++] = used ? (float)body->shapeCount : 0.0f;
	}
	for ( int i = 0; i < world->shapes.count; ++i )
	{
		b3Shape* shape = world->shapes.data + i;
		bool used = shape->id != B3_NULL_INDEX;
		out[n++] = (float)shape->generation;
		out[n++] = (float)shape->id;
		out[n++] = used ? (float)shape->bodyId : 0.0f;
		out[n++] = used ? (float)shape->prevShapeId : 0.0f;
		out[n++] = used ? (float)shape->nextShapeId : 0.0f;
	}
	for ( int i = 0; i < b3GetSolverSetCount( world ); ++i )
	{
		b3SolverSet* set = b3GetSolverSet( world, i );
		out[n++] = (float)set->setIndex;
		out[n++] = (float)set->bodySims.count;
	}
	return n;
}

// Writes the inputs of bodyLifetime: a body, a sphere, a capsule, a hull, a
// second pose and a second mass.
static int putBodyLifetime( float* f, int c )
{
	int n = 0;
	// With equal principal inertias, only the terms off the diagonal decide
	// whether the body is isotropic.
	bool offDiagonal = c % 6 == 2;
	f[n++] = offDiagonal ? randomRange( 0.2f, 0.36f ) : randomRange( 0.0f, 0.2f );
	f[n++] = (float)( c % 3 == 1 ? c / 3 % 3 : b3_dynamicBody );
	f[n++] = (float)( c % 7 == 3 );	 // fixed rotation
	f[n++] = (float)( c % 11 != 4 ); // enabled
	f[n++] = (float)( c % 13 != 5 ); // awake
	f[n++] = (float)( c % 5 != 2 );	 // mass from the shapes at once
	n += put3( f + n, randomVector() );
	n += put4( f + n, randomQuat() );
	n += put3( f + n, randomVector() );
	n += put3( f + n, randomVector() );

	f[n++] = c % 8 == 6 ? 0.0f : randomRange( 1.0f, 2000.0f );
	n += put3( f + n, gridPoint() );
	f[n++] = randomRange( 0.0f, 1.0f );

	b3Vec3 p = gridPoint();
	n += put3( f + n, p );
	n += put3( f + n, c % 4 == 1 ? p : gridPoint() );
	f[n++] = randomRange( 0.01f, 1.0f );

	n += put3( f + n, (b3Vec3){ randomRange( 0.1f, 2 ), randomRange( 0.1f, 2 ), randomRange( 0.1f, 2 ) } );
	n += put3( f + n, gridPoint() );
	n += put4( f + n, randomQuat() );
	n += put3( f + n, (b3Vec3){ randomRange( -2, 2 ), randomRange( 0.5f, 2 ), 1.0f } );

	n += put3( f + n, c % 2 ? randomVector() : b3MulAdd( get3( f + 6 ), 0.0001f, randomUnit() ) );
	n += put4( f + n, randomQuat() );
	f[n++] = c % 9 == 7 ? 0.0f : randomRange( 0.5f, 50.0f );
	n += put3( f + n, gridPoint() );
	b3Vec3 inertia = { randomRange( 1, 9 ), randomRange( 1, 9 ), randomRange( 1, 9 ) };
	n += put3( f + n, offDiagonal ? b3Vec3_one : inertia );
	return n;
}

static int bodyLifetime( float* out, const float* f )
{
	b3WorldDef worldDef = b3DefaultWorldDef();
	worldDef.isotropicInertiaTolerance = f[0];
	b3WorldId worldId = b3CreateWorld( &worldDef );

	b3BodyDef bodyDef = b3DefaultBodyDef();
	bodyDef.type = (b3BodyType)(int)f[1];
	bodyDef.fixedRotation = f[2] != 0.0f;
	bodyDef.isEnabled = f[3] != 0.0f;
	bodyDef.isAwake = f[4] != 0.0f;
	bodyDef.position = get3( f + 6 );
	bodyDef.rotation = get4( f + 9 );
	bodyDef.linearVelocity = get3( f + 13 );
	bodyDef.angularVelocity = get3( f + 16 );
	b3BodyId bodyId = b3CreateBody( worldId, &bodyDef );

	b3ShapeDef shapeDef = b3DefaultShapeDef();
	shapeDef.updateBodyMass = f[5] != 0.0f;
	shapeDef.density = f[19];
	b3Sphere sphere = getSphere( f + 20 );
	b3CreateSphereShape( bodyId, &shapeDef, &sphere );
	shapeDef.density = 500.0f;
	shapeDef.enableHitEvents = true;
	b3Capsule capsule = getCapsule( f + 24 );
	b3ShapeId capsuleId = b3CreateCapsuleShape( bodyId, &shapeDef, &capsule );
	b3BoxHull box = b3MakeBoxHull( f[31], f[32], f[33] );
	b3CreateTransformedHullShape( bodyId, &shapeDef, &box.base, get7( f + 34 ), get3( f + 41 ) );
	int n = putBody( out, bodyId );

	b3DestroyShape( capsuleId, f[5] != 0.0f );
	b3Body_ApplyMassFromShapes( bodyId );
	b3Body_SetTransform( bodyId, get3( f + 44 ), get4( f + 47 ) );
	n += putBody( out + n, bodyId );

	b3MassData massData = { f[51], get3( f + 52 ), { { f[55], 0.25f, 0.0f }, { 0.25f, f[56], 0.125f }, { 0.0f, 0.125f, f[57] } } };
	b3Body_SetMassData( bodyId, massData );
	n += putBody( out + n, bodyId );

	b3DestroyWorld( worldId );
	return n;
}

// Creates and destroys bodies and shapes in a random order. Two inputs select
// each operation and its target.
static int worldLinks( float* out, const float* f, int count )
{
	b3WorldDef worldDef = b3DefaultWorldDef();
	b3WorldId worldId = b3CreateWorld( &worldDef );
	b3BodyId bodies[128];
	int bodyCount = 0;

	for ( int i = 0; i < count; i += 2 )
	{
		int kind = (int)f[i], pick = (int)f[i + 1];
		if ( kind < 6 || bodyCount == 0 )
		{
			b3BodyDef def = b3DefaultBodyDef();
			def.type = (b3BodyType)( pick % 3 );
			def.isEnabled = pick % 5 != 0;
			def.isAwake = pick % 4 != 0;
			bodies[bodyCount++] = b3CreateBody( worldId, &def );
		}
		else if ( kind < 11 )
		{
			b3ShapeDef def = b3DefaultShapeDef();
			b3Sphere sphere = { { 0.0f, 0.0f, 0.0f }, 1.0f };
			b3CreateSphereShape( bodies[pick % bodyCount], &def, &sphere );
		}
		else if ( kind < 13 )
		{
			b3ShapeId shapes[32];
			int shapeCount = b3Body_GetShapes( bodies[pick % bodyCount], shapes, 32 );
			if ( shapeCount > 0 )
			{
				b3DestroyShape( shapes[pick / 7 % shapeCount], true );
			}
		}
		else
		{
			b3DestroyBody( bodies[pick % bodyCount] );
			bodies[pick % bodyCount] = bodies[bodyCount - 1];
			bodyCount -= 1;
		}
	}

	int n = putLinks( out, b3GetWorldFromId( worldId ) );
	b3DestroyWorld( worldId );
	return n;
}

// Writes the inputs of bodySteps. The total time stays below the time to
// sleep.
static int putBodySteps( float* f, int c )
{
	int n = 0;
	f[n++] = 1.0f / ( c % 3 == 0 ? 60.0f : c % 3 == 1 ? 30.0f : randomRange( 50.0f, 240.0f ) );
	f[n++] = (float)( 1 + c % 5 );
	f[n++] = (float)( 1 + c % 13 );
	n += put3( f + n, c % 4 == 1 ? b3Vec3_zero : (b3Vec3){ randomRange( -2, 2 ), randomRange( -20, 20 ), 0.5f } );
	f[n++] = c % 6 == 3 ? 5.0f : 400.0f;	// speed limit
	f[n++] = c % 9 == 2 ? 1.0f : 0.1f;		// isotropic tolerance
	f[n++] = (float)( c % 11 != 5 );		// world sleep
	f[n++] = (float)( c % 7 != 4 );			// world continuous
	f[n++] = (float)( c % 8 == 5 || c % 16 == 6 ? b3_kinematicBody : b3_dynamicBody );
	f[n++] = (float)( c % 12 == 7 );		// fixed rotation
	f[n++] = (float)( c % 5 == 3 );			// bullet
	f[n++] = (float)( c % 10 == 6 );		// fast rotation
	f[n++] = (float)( c % 13 != 9 );		// body sleep
	f[n++] = (float)( c % 6 != 4 );			// awake
	f[n++] = randomRange( -1.0f, 2.0f );	// gravity scale
	f[n++] = c % 2 ? randomRange( 0.0f, 3.0f ) : 0.0f;
	f[n++] = c % 2 ? randomRange( 0.0f, 3.0f ) : 0.0f;
	f[n++] = randomRange( 0.01f, 0.5f );	// sleep threshold
	f[n++] = randomRange( 0.0f, 0.5f );		// safety factor
	n += put3( f + n, randomVector() );
	n += put4( f + n, randomQuat() );
	float speed = c % 4 == 1 ? 0.02f : 12.0f;
	n += put3( f + n, (b3Vec3){ randomRange( -speed, speed ), randomRange( -speed, speed ), randomRange( -speed, speed ) } );
	speed = c % 4 == 1 ? 0.02f : c % 4 == 2 ? 60.0f : 6.0f;
	n += put3( f + n, (b3Vec3){ randomRange( -speed, speed ), randomRange( -speed, speed ), randomRange( -speed, speed ) } );
	n += put3( f + n, (b3Vec3){ randomRange( 0.1f, 2 ), randomRange( 0.1f, 2 ), randomRange( 0.1f, 2 ) } );
	n += put3( f + n, gridPoint() );
	f[n++] = randomRange( 0.1f, 1.0f );
	float force = c % 4 == 1 ? 0.0f : 50000.0f;
	for ( int i = 0; i < 4; ++i )
	{
		n += put3( f + n, (b3Vec3){ randomRange( -force, force ), randomRange( -force, force ), randomRange( -force, force ) } );
	}

	if ( c % 12 == 10 )
	{
		// A strong damping on a spin: the body turns more than its last
		// velocity tells.
		f[2] = (float)( 1 + c / 12 % 3 );
		f[9] = 1.0f;
		f[15] = 1.0f;
		f[16] = 0.0f;
		f[18] = 60.0f;
		f[20] = 0.04f * ( 1 + c / 12 );
		memset( f + 28, 0, 3 * sizeof( float ) );
		memset( f + 41, 0, 12 * sizeof( float ) );
		for ( int i = 31; i < 34; ++i )
		{
			f[i] *= 0.2f;
		}
	}
	if ( c % 8 == 1 )
	{
		// A torque after the first step: the body rests, then moves.
		f[4] = 0.0f;
		f[3] = 0.0f;
		f[5] = 0.0f;
		f[51] = 4000.0f;
	}
	return n;
}

// Steps one body under forces. Writes its state after the first step and
// after the last one.
static int bodySteps( float* out, const float* f )
{
	float timeStep = f[0];
	int subStepCount = (int)f[1], stepCount = (int)f[2];
	b3WorldDef worldDef = b3DefaultWorldDef();
	worldDef.gravity = get3( f + 3 );
	worldDef.maximumLinearSpeed = f[6];
	worldDef.isotropicInertiaTolerance = f[7];
	worldDef.enableSleep = f[8] != 0.0f;
	worldDef.enableContinuous = f[9] != 0.0f;
	b3WorldId worldId = b3CreateWorld( &worldDef );

	b3BodyDef bodyDef = b3DefaultBodyDef();
	bodyDef.type = (b3BodyType)(int)f[10];
	bodyDef.fixedRotation = f[11] != 0.0f;
	bodyDef.isBullet = f[12] != 0.0f;
	bodyDef.allowFastRotation = f[13] != 0.0f;
	bodyDef.enableSleep = f[14] != 0.0f;
	bodyDef.isAwake = f[15] != 0.0f;
	bodyDef.gravityScale = f[16];
	bodyDef.linearDamping = f[17];
	bodyDef.angularDamping = f[18];
	bodyDef.sleepThreshold = f[19];
	bodyDef.safetyFactor = f[20];
	bodyDef.position = get3( f + 21 );
	bodyDef.rotation = get4( f + 24 );
	bodyDef.linearVelocity = get3( f + 28 );
	bodyDef.angularVelocity = get3( f + 31 );
	b3BodyId bodyId = b3CreateBody( worldId, &bodyDef );

	b3ShapeDef shapeDef = b3DefaultShapeDef();
	b3BoxHull box = b3MakeBoxHull( f[34], f[35], f[36] );
	b3CreateHullShape( bodyId, &shapeDef, &box.base );
	b3Sphere sphere = getSphere( f + 37 );
	b3CreateSphereShape( bodyId, &shapeDef, &sphere );

	b3Body_ApplyForce( bodyId, get3( f + 41 ), get3( f + 21 ), true );
	b3Body_ApplyForceToCenter( bodyId, get3( f + 44 ), false );
	b3Body_ApplyTorque( bodyId, get3( f + 47 ), false );

	int n = 0;
	for ( int i = 0; i < stepCount; ++i )
	{
		b3World_Step( worldId, timeStep, subStepCount );
		if ( i == 0 || i == stepCount - 1 )
		{
			n += putBody( out + n, bodyId );
			out[n++] = b3GetWorldFromId( worldId )->bodies.data[0].sleepTime;
			b3BodyEvents events = b3World_GetBodyEvents( worldId );
			out[n++] = (float)events.moveCount;
			n += events.moveCount > 0 ? put7( out + n, events.moveEvents[0].transform ) : 0;
		}
		b3Body_ApplyTorque( bodyId, get3( f + 50 ), false );
	}
	n += putBits( out + n, b3HashWorldState( b3GetWorldFromId( worldId ) ) );
	b3DestroyWorld( worldId );
	return n;
}

// Steps 20 bodies that never meet. One input in seven selects the kind of a
// body. Between two steps it wakes a body, or destroys one. Writes the hash of
// the world after each step.
static int worldSteps( float* out, const float* f )
{
	b3WorldDef worldDef = b3DefaultWorldDef();
	b3WorldId worldId = b3CreateWorld( &worldDef );
	b3BodyId bodies[20];
	for ( int i = 0; i < 20; ++i )
	{
		const float* g = f + 7 * i;
		int kind = (int)g[0];
		b3BodyDef def = b3DefaultBodyDef();
		def.type = (b3BodyType)( kind % 3 );
		def.isAwake = kind % 4 != 0;
		def.isEnabled = kind % 7 != 0;
		def.fixedRotation = kind % 5 == 0;
		def.position = (b3Vec3){ 100.0f * i, 0.0f, 0.0f };
		def.linearVelocity = get3( g + 1 );
		def.angularVelocity = get3( g + 4 );
		bodies[i] = b3CreateBody( worldId, &def );
		b3ShapeDef shapeDef = b3DefaultShapeDef();
		b3BoxHull box = b3MakeBoxHull( 0.5f, 1.0f, 2.0f );
		b3CreateHullShape( bodies[i], &shapeDef, &box.base );
	}

	int n = 0;
	for ( int i = 0; i < 20; ++i )
	{
		b3World_Step( worldId, 1.0f / 60.0f, 4 );
		n += putBits( out + n, b3HashWorldState( b3GetWorldFromId( worldId ) ) );
		switch ( i % 4 )
		{
			case 0: b3Body_SetLinearVelocity( bodies[i], get3( f + 7 * i + 4 ) ); break;
			case 1: b3Body_SetAngularVelocity( bodies[i], get3( f + 7 * i + 1 ) ); break;
			case 2: b3Body_ApplyForceToCenter( bodies[i], (b3Vec3){ 1e4f, 2e4f, 3e4f }, true ); break;
			default: b3DestroyBody( bodies[i] ); break;
		}
	}
	n += putLinks( out + n, b3GetWorldFromId( worldId ) );
	b3DestroyWorld( worldId );
	return n;
}

// A second copy of distance.c gives access to its static functions. The names
// of its public functions change, because the library has them too.
#define b3GetProxySupport copyGetProxySupport
#define b3GetPointSupport copyGetPointSupport
#define b3ShapeDistance copyShapeDistance
#define b3ShapeCast copyShapeCast
#define b3GetSweepTransform copyGetSweepTransform
#define b3TimeOfImpact copyTimeOfImpact
#include "distance.c"
#undef b3GetProxySupport
#undef b3GetPointSupport
#undef b3ShapeDistance
#undef b3ShapeCast
#undef b3GetSweepTransform
#undef b3TimeOfImpact

// Solves a simplex. The four functions have regions that the distance
// algorithm does not reach.
static int solveSimplex( float* out, const float* f )
{
	b3Simplex simplex = { 0 };
	simplex.count = (int)f[0];
	for ( int i = 0; i < simplex.count; ++i )
	{
		simplex.vertices[i].indexA = i;
		simplex.vertices[i].w = get3( f + 1 + 3 * i );
	}
	out[0] = b3GetMetric( &simplex );
	bool solved = simplex.count == 2   ? b3SolveSimplex2( &simplex )
				  : simplex.count == 3 ? b3SolveSimplex3( &simplex )
									   : b3SolveSimplex4( &simplex );
	out[1] = (float)solved;
	int n = 2;
	for ( int i = 0; solved && i < simplex.count; ++i )
	{
		out[n++] = (float)simplex.vertices[i].indexA;
		out[n++] = simplex.vertices[i].a;
	}
	return n;
}

// Writes a point, a segment, a triangle, a box, a flat box or a cloud.
static int putProxy( float* f, int kind )
{
	int counts[] = { 1, 2, 3, 8, 8, 12 };
	int count = counts[kind % 6];
	b3Vec3 half = { randomRange( 0.2f, 1.5f ), randomRange( 0.2f, 1.5f ), kind % 6 == 4 ? 0.01f : 0.7f };
	f[0] = (float)count;
	f[1] = kind % 6 < 2 || kind % 5 == 0 ? randomRange( 0.02f, 0.5f ) : 0.0f;
	for ( int i = 0; i < count; ++i )
	{
		b3Vec3 p = kind % 4 == 1 ? gridPoint() : randomVector();
		if ( count == 8 )
		{
			p = (b3Vec3){ i & 1 ? half.x : -half.x, i & 2 ? half.y : -half.y, i & 4 ? half.z : -half.z };
		}
		put3( f + 2 + 3 * i, p );
	}
	return 2 + 3 * count;
}

static b3ShapeProxy getProxy( const float* f, int* n )
{
	const float* g = f + *n;
	int count = (int)g[0];
	*n += 2 + 3 * count;
	return (b3ShapeProxy){ (const b3Vec3*)( g + 2 ), count, g[1] };
}

// Returns a pose of proxy B with a chosen distance to proxy A.
static b3Transform placeProxy( const float* f, float gap )
{
	int n = 0;
	b3DistanceInput input = { 0 };
	input.proxyA = getProxy( f, &n );
	input.proxyB = getProxy( f, &n );
	input.transform = (b3Transform){ b3MulSV( 4.0f, b3Normalize( randomVector() ) ), randomQuat() };
	b3SimplexCache cache = { 0 };
	b3DistanceOutput closest = b3ShapeDistance( &input, &cache, NULL, 0 );
	input.transform.p = b3MulAdd( input.transform.p, gap - closest.distance, closest.normal );
	return input.transform;
}

static int putDistance( float* out, b3DistanceOutput d )
{
	int n = put3( out, d.pointA );
	n += put3( out + n, d.pointB );
	n += put3( out + n, d.normal );
	out[n++] = d.distance;
	out[n++] = (float)d.iterations;
	out[n++] = (float)d.simplexCount;
	return n;
}

// Runs a query, and a second one from the cache after a small motion.
static int shapeDistance( float* out, const float* f )
{
	int n = 0, k = 0;
	b3DistanceInput input = { 0 };
	input.proxyA = getProxy( f, &k );
	input.proxyB = getProxy( f, &k );
	input.transform = get7( f + k );
	input.useRadii = f[k + 7] != 0.0f;
	b3SimplexCache cache = { 0 };
	for ( int i = 0; i < 2; ++i )
	{
		b3Simplex simplexes[5];
		b3DistanceOutput output = b3ShapeDistance( &input, &cache, simplexes, 5 );
		n += putDistance( out + n, output );
		for ( int j = 0; j < output.simplexCount; ++j )
		{
			out[n++] = (float)simplexes[j].count;
			for ( int v = 0; v < simplexes[j].count; ++v )
			{
				b3SimplexVertex* vertex = simplexes[j].vertices + v;
				out[n++] = (float)vertex->indexA;
				out[n++] = (float)vertex->indexB;
				out[n++] = vertex->a;
				n += put3( out + n, vertex->w );
			}
		}
		out[n++] = cache.metric;
		out[n++] = (float)cache.count;
		input.transform = get7( f + k + 8 );
	}
	return n;
}

static b3Sweep getSweep( const float* f )
{
	return (b3Sweep){ get3( f ), get3( f + 3 ), get3( f + 6 ), get4( f + 9 ), get4( f + 13 ) };
}

// Chooses the axis from given indices, and measures along it.
static int separation( float* out, const float* f )
{
	int k = 0;
	b3ShapeProxy proxyA = getProxy( f, &k );
	b3ShapeProxy proxyB = getProxy( f, &k );
	b3Sweep sweepA = getSweep( f + k );
	b3Sweep sweepB = getSweep( f + k + 17 );
	k += 34;
	b3SimplexCache cache = { 0 };
	cache.count = (uint16_t)f[k];
	for ( int i = 0; i < 3; ++i )
	{
		cache.indexA[i] = (uint8_t)f[k + 1 + i];
		cache.indexB[i] = (uint8_t)f[k + 4 + i];
	}
	float t = f[k + 10];
	b3SeparationFunction fcn =
		b3MakeSeparationFunction( cache, &proxyA, &sweepA, &proxyB, &sweepB, get3( f + k + 7 ), t );
	int n = 0;
	for ( int i = 0; i < 2; ++i )
	{
		int indexA = 0, indexB = 0;
		out[n++] = (float)( fcn.type - b3_separationVertices );
		n += put3( out + n, fcn.witness1 );
		out[n++] = b3FindMinSeparation( &fcn, &indexA, &indexB, t );
		out[n++] = (float)b3MaxInt( indexA, 0 );
		out[n++] = (float)b3MaxInt( indexB, 0 );
		out[n++] = b3EvaluateSeparation( &fcn, indexA, indexB, 0.7f );
		if ( fcn.type == b3_separationEdges )
		{
			b3ForceFixedAxis( &fcn, 0.4f );
		}
	}
	return n;
}

static int putCastSteps( float* out, b3CastOutput c )
{
	int n = putCast( out, c );
	out[n] = (float)c.iterations;
	out[n + 1] = (float)c.triangleIndex;
	return n + 2;
}

// Writes a sweep that starts at a transform.
static int putSweep( float* f, b3Transform start, b3Vec3 localCenter, b3Vec3 translation, float angle )
{
	b3Quat turn = b3MakeQuatFromAxisAngle( b3Normalize( randomVector() ), angle );
	b3Vec3 c1 = b3TransformPoint( start, localCenter );
	int n = put3( f, localCenter );
	n += put3( f + n, c1 );
	n += put3( f + n, b3Add( c1, translation ) );
	n += put4( f + n, start.q );
	n += put4( f + n, b3MulQuat( turn, start.q ) );
	return n;
}

// Clips a polygon with three planes. Writes each polygon.
static int clipPolygon( float* out, const float* f )
{
	b3Plane refPlane = getPlane( f );
	int count = (int)f[16];
	b3ClipVertex buffers[2][32];
	for ( int i = 0; i < count; ++i )
	{
		b3ClipVertex* v = buffers[0] + i;
		v->position = get3( f + 17 + 3 * i );
		v->separation = b3PlaneSeparation( refPlane, v->position );
		v->pair = b3MakeFeaturePair( b3_featureShapeB, 2 * i, b3_featureShapeB, 2 * ( ( i + 1 ) % count ) );
	}

	int n = 0;
	for ( int i = 0; i < 3 && count >= 3; ++i )
	{
		b3ClipVertex* polygon = buffers[( i + 1 ) % 2];
		count = b3ClipPolygon( polygon, buffers[i % 2], count, getPlane( f + 4 + 4 * i ), 200 + i, refPlane );
		out[n++] = (float)count;
		for ( int j = 0; j < count; ++j )
		{
			n += put3( out + n, polygon[j].position );
			out[n++] = polygon[j].separation;
			uint64_t id = b3MakeFeatureId( polygon[j].pair );
			n += putBits( out + n, id << 32 | b3MakeFeatureId( b3FlipPair( polygon[j].pair ) ) );
		}
	}
	return n;
}

// Writes a convex hull: the half widths and the transform of a box, or a
// cloud of up to 24 points. A count of zero means a box.
static int putConvex( float* f, int kind )
{
	if ( kind % 6 < 3 )
	{
		b3Vec3 half = { randomRange( 0.2f, 1.5f ), kind % 6 == 2 ? 0.02f : randomRange( 0.2f, 1.5f ), randomRange( 0.2f, 1.5f ) };
		f[0] = 0.0f;
		put3( f + 1, half );
		put7( f + 4, kind % 6 == 1 ? ( b3Transform ){ b3MulSV( 0.05f, randomVector() ), randomQuat() } : b3Transform_identity );
		return 11;
	}

	int count;
	do
	{
		int sides = 5 + (int)( randomBits() >> 29 );
		// A very small prism has contact points that are too close to keep.
		float size = randomBits() >> 30 == 0 ? 0.012f : 1.0f;
		count = kind % 6 == 3 ? 8 + (int)( randomBits() >> 28 ) % 13 : kind % 6 == 4 ? 2 * sides : 24;
		for ( int i = 0; i < count; ++i )
		{
			b3Vec3 p = { randomRange( -1, 1 ), randomRange( -1, 1 ), randomRange( -1, 1 ) };
			if ( kind % 6 == 4 )
			{
				b3CosSin cs = b3ComputeCosSin( 6.2831853f * (float)( i / 2 ) / (float)sides );
				p = b3MulSV( size, (b3Vec3){ cs.cosine, i % 2 ? 0.5f : -0.5f, cs.sine } );
			}
			put3( f + 1 + 3 * i, kind % 6 == 5 ? b3Normalize( p ) : p );
		}
	}
	while ( b3CreateHull( (const b3Vec3*)( f + 1 ), count, B3_MAX_HULL_VERTICES ) == NULL );
	f[0] = (float)count;
	return 1 + 3 * count;
}

// The hulls leak. The tool ends at once.
static b3HullData* getConvex( const float* f, int* n )
{
	const float* g = f + *n;
	int count = (int)g[0];
	if ( count == 0 )
	{
		b3BoxHull* box = malloc( sizeof( b3BoxHull ) );
		*box = b3MakeTransformedBoxHull( g[1], g[2], g[3], get7( g + 4 ) );
		*n += 11;
		return &box->base;
	}
	*n += 1 + 3 * count;
	return b3CreateHull( (const b3Vec3*)( g + 1 ), count, B3_MAX_HULL_VERTICES );
}

static int putCapsule( float* f, int c )
{
	b3Vec3 half = c % 3 ? (b3Vec3){ randomRange( 0.1f, 1.5f ), 0.0f, 0.0f } : randomVector();
	half = c % 11 == 10 ? b3MulSV( 0.001f, half ) : half;
	b3Vec3 center = c % 2 ? b3MulSV( 0.1f, randomVector() ) : b3Vec3_zero;
	put3( f, b3Sub( center, half ) );
	put3( f + 3, b3Add( center, half ) );
	f[6] = randomRange( 0.05f, 0.5f );
	return 7;
}

static int putSphere( float* f, int c )
{
	put3( f, c % 4 ? b3MulSV( 0.1f, randomVector() ) : b3Vec3_zero );
	f[3] = randomRange( 0.05f, 1.0f );
	return 4;
}

// Returns a pose of B where the points of B are at a chosen distance from the
// points of A. Some poses align the axes, so that the features tie.
static b3Transform placeConvex( const b3Vec3* a, int countA, const b3Vec3* b, int countB, float radius, int c )
{
	static const float gaps[8] = { -0.3f, -0.05f, -0.005f, 0.0f, 0.01f, 0.019f, 0.021f, 0.2f };
	b3Vec3 up = { c % 8 < 4 ? 0.0f : randomRange( -0.1f, 0.1f ), 1.0f, 0.0f };
	b3Vec3 direction = c % 3 ? up : b3Normalize( randomVector() );
	b3Vec3 axes[3] = { { 1, 0, 0 }, { 0, 1, 0 }, { 0, 0, 1 } };
	b3Quat q = randomQuat();
	switch ( c % 4 )
	{
		case 0: q = b3Quat_identity; break;
		case 1: q = b3MakeQuatFromAxisAngle( axes[c / 4 % 3], 0.7853981634f * (float)( 1 + c / 12 % 2 ) ); break;
		case 2: q = b3MakeQuatFromAxisAngle( randomUnit(), c % 8 == 2 ? randomRange( -0.004f, 0.004f ) : randomRange( -0.06f, 0.06f ) ); break;
	}

	b3DistanceInput input = { 0 };
	input.proxyA = (b3ShapeProxy){ a, countA, 0.0f };
	input.proxyB = (b3ShapeProxy){ b, countB, 0.0f };
	input.transform = (b3Transform){ b3MulSV( 8.0f, direction ), q };
	b3SimplexCache cache = { 0 };
	b3DistanceOutput closest = b3ShapeDistance( &input, &cache, NULL, 0 );
	// One pose in eight has B deep inside A.
	float gap = c % 16 == 7 ? -0.9f : radius + gaps[randomBits() >> 29];
	b3Vec3 side = c % 5 ? b3Vec3_zero : (b3Vec3){ randomRange( -0.5f, 0.5f ), 0.0f, randomRange( -0.5f, 0.5f ) };
	input.transform.p = b3Add( b3MulAdd( input.transform.p, gap - closest.distance, closest.normal ), side );
	return input.transform;
}

// Writes a pose and the poses after small motions.
static int putMotion( float* f, b3Transform t, int count )
{
	static const float speeds[4] = { 0.0f, 0.001f, 0.01f, 0.1f };
	for ( int i = 0; i < count; ++i )
	{
		put7( f + 7 * i, t );
		float speed = speeds[randomBits() >> 30];
		t.p = b3MulAdd( t.p, speed, randomVector() );
		t.q = b3NormalizeQuat( b3MulQuat( t.q, b3MakeQuatFromAxisAngle( randomUnit(), speed ) ) );
		if ( randomBits() >> 28 == 0 )
		{
			// A jump turns B over, so the cached features do not face each other.
			t.q = b3MulQuat( t.q, (b3Quat){ { 1.0f, 0.0f, 0.0f }, 0.0f } );
		}
	}
	return 7 * count;
}

static int putManifold( float* out, const b3LocalManifold* m )
{
	int n = 0;
	out[n++] = (float)m->pointCount;
	if ( m->pointCount > 0 )
	{
		n += put3( out + n, m->normal );
	}
	for ( int i = 0; i < m->pointCount; ++i )
	{
		n += put3( out + n, m->points[i].point );
		out[n++] = m->points[i].separation;
		n += putBits( out + n, b3MakeFeatureId( m->points[i].pair ) );
	}
	return n;
}

static int putAxis( float* out, b3SeparatingAxis axis )
{
	int n = put3( out, axis.normal );
	out[n++] = axis.separation;
	out[n++] = (float)axis.indexA;
	out[n++] = (float)axis.indexB;
	return n;
}

// Collides two hulls in each pose. A manual axis goes in the cache each time.
static int collideHulls( float* out, const float* f )
{
	int k = 0, n = 0;
	b3HullData* hullA = getConvex( f, &k );
	b3HullData* hullB = getConvex( f, &k );
	int manual = (int)f[k++];
	b3SATCache cache = { 0 };
	for ( int i = 0; i < 4; ++i )
	{
		if ( manual != 0 )
		{
			cache = (b3SATCache){ .type = (uint8_t)manual };
		}
		b3LocalManifoldPoint points[4] = { 0 };
		b3LocalManifold m = { .points = points };
		b3CollideHulls( &m, 4, hullA, hullB, get7( f + k + 7 * i ), &cache );
		n += putManifold( out + n, &m );
		out[n++] = cache.separation;
		out[n++] = (float)cache.type;
		out[n++] = (float)cache.indexA;
		out[n++] = (float)cache.indexB;
		out[n++] = (float)cache.hit;
	}
	return n;
}

// Returns a triangle that looks up, in different sizes.
static void makeTriangle( b3Vec3* v, int c )
{
	float size = c % 4 == 2 ? 8.0f : 1.0f;
	v[0] = (b3Vec3){ -size, 0.0f, -size };
	v[1] = (b3Vec3){ -size, 0.0f, size };
	v[2] = (b3Vec3){ size, 0.0f, c % 4 == 3 ? -0.95f : -size };
	if ( c % 4 == 1 )
	{
		for ( int i = 0; i < 3; ++i )
		{
			v[i] = b3Add( v[i], (b3Vec3){ randomRange( -0.5f, 0.5f ), randomRange( -0.2f, 0.2f ), randomRange( -0.5f, 0.5f ) } );
		}
	}
}

// Writes a triangle in the frame of a shape that moves.
static int putTriangles( float* f, const b3Vec3* triangle, b3Transform t, int count )
{
	float motion[7 * 8];
	putMotion( motion, t, count );
	for ( int i = 0; i < 3 * count; ++i )
	{
		put3( f + 3 * i, b3InvTransformPoint( get7( motion + 7 * ( i / 3 ) ), triangle[i % 3] ) );
	}
	return 9 * count;
}

static int putTriangleManifold( float* out, const b3LocalManifold* m )
{
	int n = putManifold( out, m );
	if ( m->pointCount > 0 )
	{
		out[n++] = (float)m->feature;
	}
	return n;
}

// Adds and removes pairs. Writes each answer and then the slots.
static int pairSet( float* out, const float* f, int count )
{
	b3HashSet set = b3CreateSet( 1 );
	int n = 0;
	for ( int i = 0; i < count; i += 3 )
	{
		uint64_t key = b3ShapePairKey( (int)f[i + 1], (int)f[i + 2], 0 );
		out[n++] = (float)( f[i] < 5.0f ? b3AddKey( &set, key ) : b3RemoveKey( &set, key ) );
	}
	out[n++] = (float)set.count;
	for ( uint32_t i = 0; i < set.capacity; ++i )
	{
		n += putBits( out + n, set.items[i].key );
	}
	b3DestroySet( &set );
	return n;
}

// Writes the lists of contacts of the bodies and of the solver sets.
static int putContactLinks( float* out, b3World* world )
{
	int n = putLinks( out, world );
	for ( int i = 0; i < world->bodies.count; ++i )
	{
		b3Body* body = world->bodies.data + i;
		bool used = body->id != B3_NULL_INDEX;
		out[n++] = used ? (float)body->headContactKey : 0.0f;
		out[n++] = used ? (float)body->contactCount : 0.0f;
	}
	for ( int i = 0; i < world->contacts.count; ++i )
	{
		b3Contact* contact = world->contacts.data + i;
		out[n++] = (float)contact->generation;
		out[n++] = (float)contact->contactId;
		if ( contact->contactId == B3_NULL_INDEX )
		{
			continue;
		}
		out[n++] = (float)contact->setIndex;
		out[n++] = (float)contact->localIndex;
		out[n++] = (float)contact->shapeIdA;
		out[n++] = (float)contact->shapeIdB;
		out[n++] = (float)contact->encodedBodySimA;
		out[n++] = (float)contact->encodedBodySimB;
		n += putBits( out + n, contact->flags );
		out[n++] = contact->rollingResistance;
		for ( int j = 0; j < 2; ++j )
		{
			out[n++] = (float)contact->edges[j].bodyId;
			out[n++] = (float)contact->edges[j].prevKey;
			out[n++] = (float)contact->edges[j].nextKey;
		}
	}
	for ( int i = 0; i < b3GetSolverSetCount( world ); ++i )
	{
		b3SolverSet* set = b3GetSolverSet( world, i );
		out[n++] = (float)set->contactIndices.count;
		for ( int j = 0; j < set->contactIndices.count; ++j )
		{
			out[n++] = (float)set->contactIndices.data[j];
		}
	}
	out[n++] = (float)world->broadPhase.pairSet.count;
	for ( int i = 0; i < world->contactEndEvents[0].count; ++i )
	{
		b3ContactEndTouchEvent* event = world->contactEndEvents[0].data + i;
		n += putBits( out + n, b3StoreShapeId( event->shapeIdA ) );
		n += putBits( out + n, b3StoreShapeId( event->shapeIdB ) );
		out[n++] = (float)event->contactId.index1;
		out[n++] = (float)event->contactId.generation;
	}
	return n;
}

static b3ShapeId createContactShape( b3BodyId bodyId, int kind, int pick )
{
	b3ShapeDef def = b3DefaultShapeDef();
	def.baseMaterial.rollingResistance = 0.01f * (float)( pick % 4 );
	def.enableContactEvents = pick % 2 == 0;
	def.enableHitEvents = pick % 5 == 0;
	def.enablePreSolveEvents = pick % 6 == 0;
	def.enableSpeculativeContact = pick % 7 != 0;
	if ( kind == 0 )
	{
		b3Sphere sphere = { { 0.0f, 0.0f, 0.0f }, 0.5f };
		return b3CreateSphereShape( bodyId, &def, &sphere );
	}
	if ( kind == 1 )
	{
		b3Capsule capsule = { { -1.0f, 0.0f, 0.0f }, { 1.0f, 0.0f, 0.0f }, 0.25f };
		return b3CreateCapsuleShape( bodyId, &def, &capsule );
	}
	b3BoxHull box = b3MakeBoxHull( 0.5f, 0.5f, 0.5f );
	return b3CreateHullShape( bodyId, &def, &box.base );
}

// Creates and destroys bodies, shapes and contacts in a random order. Two
// inputs select each operation and its target.
static int contactLinks( float* out, const float* f, int count )
{
	b3WorldDef worldDef = b3DefaultWorldDef();
	b3WorldId worldId = b3CreateWorld( &worldDef );
	b3World* world = b3GetWorldFromId( worldId );
	b3BodyId bodies[128];
	int bodyCount = 0;

	for ( int i = 0; i < count; i += 2 )
	{
		int kind = (int)f[i], pick = (int)f[i + 1];
		if ( kind < 4 || bodyCount < 2 )
		{
			b3BodyDef def = b3DefaultBodyDef();
			def.type = (b3BodyType)( pick % 3 );
			def.isEnabled = pick % 11 != 0;
			def.isAwake = pick % 5 > 1;
			def.enableContactRecycling = pick % 13 != 0;
			bodies[bodyCount] = b3CreateBody( worldId, &def );
			createContactShape( bodies[bodyCount], pick / 7 % 3, pick );
			bodyCount += 1;
			continue;
		}
		b3BodyId target = bodies[pick % bodyCount];
		if ( kind < 5 )
		{
			createContactShape( target, pick / 7 % 3, pick );
		}
		else if ( kind < 14 )
		{
			b3Shape* shapeA = world->shapes.data + pick % world->shapes.count;
			b3Shape* shapeB = world->shapes.data + pick / 100 % world->shapes.count;
			if ( shapeA->id == B3_NULL_INDEX || shapeB->id == B3_NULL_INDEX || shapeA->bodyId == shapeB->bodyId )
			{
				continue;
			}
			int setA = world->bodies.data[shapeA->bodyId].setIndex;
			int setB = world->bodies.data[shapeB->bodyId].setIndex;
			if ( setA == b3_disabledSet || setB == b3_disabledSet || ( setA == b3_staticSet && setB == b3_staticSet ) ||
				 b3ContainsKey( &world->broadPhase.pairSet, b3ShapePairKey( shapeA->id, shapeB->id, 0 ) ) )
			{
				continue;
			}
			b3CreateContact( world, shapeA, shapeB, 0 );
			b3Contact* contact = world->contacts.data + b3GetIdCapacity( &world->contactIdPool ) - 1;
			if ( pick % 3 != 0 && contact->setIndex == b3_awakeSet )
			{
				contact->flags |= b3_contactTouchingFlag;
			}
		}
		else if ( kind < 16 && world->contacts.count > 0 )
		{
			b3Contact* contact = world->contacts.data + pick % world->contacts.count;
			if ( contact->contactId != B3_NULL_INDEX )
			{
				b3DestroyContact( world, contact, pick % 2 == 0 );
			}
		}
		else if ( kind < 17 )
		{
			b3WakeBody( world, world->bodies.data + target.index1 - 1 );
		}
		else if ( kind < 18 )
		{
			b3ShapeId shapes[32];
			int shapeCount = b3Body_GetShapes( target, shapes, 32 );
			if ( shapeCount > 0 )
			{
				b3DestroyShape( shapes[pick / 7 % shapeCount], true );
			}
		}
		else
		{
			b3DestroyBody( target );
			bodies[pick % bodyCount] = bodies[bodyCount - 1];
			bodyCount -= 1;
		}
	}

	int n = putContactLinks( out, world );
	b3DestroyWorld( worldId );
	return n;
}

// Writes the geometry of a sphere, a capsule or a hull.
static int putGeometry( float* f, int kind, int c )
{
	f[0] = (float)kind;
	return 1 + ( kind == 0 ? putSphere( f + 1, c ) : kind == 1 ? putCapsule( f + 1, c ) : putConvex( f + 1, c ) );
}

typedef struct Geometry
{
	int kind;
	b3Sphere sphere;
	b3Capsule capsule;
	b3HullData* hull;
	b3SurfaceMaterial material;
} Geometry;

static Geometry getGeometry( const float* f, int* k )
{
	Geometry g = { .kind = (int)f[( *k )++], .material = b3DefaultSurfaceMaterial() };
	if ( g.kind == 0 )
	{
		g.sphere = getSphere( f + *k );
		*k += 4;
	}
	else if ( g.kind == 1 )
	{
		g.capsule = getCapsule( f + *k );
		*k += 7;
	}
	else
	{
		g.hull = getConvex( f, k );
	}
	return g;
}

static const b3Vec3* geometryPoints( const Geometry* g, int* count, float* radius )
{
	*count = g->kind == 0 ? 1 : g->kind == 1 ? 2 : g->hull->vertexCount;
	*radius = g->kind == 0 ? g->sphere.radius : g->kind == 1 ? g->capsule.radius : 0.0f;
	return g->kind == 0 ? &g->sphere.center : g->kind == 1 ? &g->capsule.center1 : b3GetHullPoints( g->hull );
}

static b3ShapeId createGeometry( b3BodyId bodyId, const b3ShapeDef* def, const Geometry* g )
{
	return g->kind == 0	  ? b3CreateSphereShape( bodyId, def, &g->sphere )
		   : g->kind == 1 ? b3CreateCapsuleShape( bodyId, def, &g->capsule )
						  : b3CreateHullShape( bodyId, def, g->hull );
}

static float s_preSolve[6];

static bool preSolve( b3ShapeId shapeIdA, b3ShapeId shapeIdB, b3Pos point, b3Vec3 normal, void* context )
{
	(void)shapeIdA;
	(void)shapeIdB;
	(void)context;
	put3( s_preSolve, point );
	put3( s_preSolve + 3, normal );
	return point.x < 0.25f;
}

static int putContact( float* out, const b3Contact* contact )
{
	int n = putBits( out, contact->flags );
	out[n++] = contact->friction;
	out[n++] = contact->restitution;
	out[n++] = contact->rollingResistance;
	n += put3( out + n, contact->tangentVelocity );
	out[n++] = (float)contact->manifoldCount;
	for ( int i = 0; i < contact->manifoldCount; ++i )
	{
		const b3Manifold* m = contact->manifolds + i;
		n += put3( out + n, m->normal );
		out[n++] = m->twistImpulse;
		n += put3( out + n, m->frictionImpulse );
		n += put3( out + n, m->rollingImpulse );
		out[n++] = (float)m->pointCount;
		for ( int j = 0; j < m->pointCount; ++j )
		{
			const b3ManifoldPoint* p = m->points + j;
			n += put3( out + n, p->anchorA );
			n += put3( out + n, p->anchorB );
			out[n++] = p->separation;
			out[n++] = p->normalImpulse;
			out[n++] = p->totalNormalImpulse;
			out[n++] = p->normalVelocity;
			n += putBits( out + n, p->featureId );
			out[n++] = (float)p->persisted;
		}
	}
	return n;
}

static void moveSim( b3BodySim* sim, b3Transform transform )
{
	sim->transform = transform;
	sim->center = b3TransformWorldPoint( transform, sim->localCenter );
}

// Updates a contact at four poses. After each update it writes impulses, moves
// body B a little and recycles the contact.
static int updateContact( float* out, const float* f )
{
	b3WorldDef worldDef = b3DefaultWorldDef();
	b3WorldId worldId = b3CreateWorld( &worldDef );
	b3World* world = b3GetWorldFromId( worldId );

	int k = 0;
	int options = (int)f[k++];
	if ( options & 1 )
	{
		b3World_SetPreSolveCallback( worldId, preSolve, NULL );
	}
	b3BodyId bodies[2];
	b3ShapeId shapes[2];
	for ( int i = 0; i < 2; ++i )
	{
		Geometry g = getGeometry( f, &k );
		b3BodyDef bodyDef = b3DefaultBodyDef();
		bodyDef.type = i == 0 && ( options & 2 ) ? b3_staticBody : b3_dynamicBody;
		bodies[i] = b3CreateBody( worldId, &bodyDef );
		b3ShapeDef def = b3DefaultShapeDef();
		def.baseMaterial.friction = f[k++];
		def.baseMaterial.restitution = f[k++];
		def.baseMaterial.rollingResistance = f[k++];
		def.baseMaterial.tangentVelocity = get3( f + k );
		k += 3;
		def.enableHitEvents = ( options & 4 ) != 0;
		def.enablePreSolveEvents = ( options & 8 ) == 0;
		b3SurfaceMaterial materials[2] = { def.baseMaterial, b3DefaultSurfaceMaterial() };
		if ( options & 16 )
		{
			// A convex shape uses the first one.
			def.materials = materials;
			def.materialCount = 2;
			def.baseMaterial.friction = 9.0f;
		}
		shapes[i] = createGeometry( bodies[i], &def, &g );
	}
	b3CreateContact( world, world->shapes.data + shapes[1].index1 - 1, world->shapes.data + shapes[0].index1 - 1, 0 );
	b3Contact* contact = world->contacts.data;
	b3Transform poseA = get7( f + k );
	k += 7;

	int n = 0;
	for ( int i = 0; i < 4; ++i )
	{
		b3BodySim* sims[2];
		for ( int j = 0; j < 2; ++j )
		{
			sims[j] = b3GetBodySim( world, world->bodies.data + bodies[j].index1 - 1 );
		}
		moveSim( sims[0], poseA );
		moveSim( sims[1], b3MulTransforms( poseA, get7( f + k + 7 * i ) ) );

		if ( i == 2 )
		{
			for ( int j = 0; j < 2; ++j )
			{
				b3Shape* shape = world->shapes.data + j;
				shape->flags &= ~b3_enableHitEvents;
				b3SurfaceMaterial* material = b3GetShapeMaterials( shape );
				material->rollingResistance = 0.0f;
			}
		}

		int a = contact->edges[0].bodyId, b = contact->edges[1].bodyId;
		contact->flags |= b3_relativeTransformValid;
		contact->cachedRotationA = sims[a]->transform.q;
		contact->cachedRotationB = sims[b]->transform.q;
		memset( s_preSolve, 0, sizeof( s_preSolve ) );
		out[n++] = (float)b3UpdateContact( world, 0, contact, world->shapes.data + contact->shapeIdA, sims[a]->localCenter,
										   &sims[a]->transform, world->shapes.data + contact->shapeIdB, sims[b]->localCenter,
										   &sims[b]->transform, false, &world->taskContexts.data[0].arena );
		memcpy( out + n, s_preSolve, sizeof( s_preSolve ) );
		n += 6 + putContact( out + n + 6, contact );

		for ( int j = 0; j < contact->manifoldCount; ++j )
		{
			b3Manifold* m = contact->manifolds;
			m->twistImpulse = 0.5f + (float)i;
			m->frictionImpulse = (b3Vec3){ 1.0f, 2.0f, (float)i };
			m->rollingImpulse = (b3Vec3){ 3.0f, (float)i, 4.0f };
			for ( int p = 0; p < m->pointCount; ++p )
			{
				m->points[p].baseSeparation = m->points[p].separation;
				m->points[p].normalImpulse = (float)( 10 * i + p + 1 );
				m->points[p].totalNormalImpulse = 7.0f;
				m->points[p].normalVelocity = -2.0f;
			}
		}
		b3Transform moved = sims[1]->transform;
		moved.p = b3Add( moved.p, get3( f + k + 28 ) );
		moved.q = b3MulQuat( get4( f + k + 31 ), moved.q );
		moveSim( sims[1], moved );
		for ( int j = 0; j < 2; ++j )
		{
			b3PrepareRecycledContact( contact, b3GetSolverSet( world, b3_awakeSet )->bodySims.data,
									  b3GetSolverSet( world, b3_staticSet )->bodySims.data );
			// The first call does nothing, because the flag is not set.
			if ( j == 1 )
			{
				n += putContact( out + n, contact );
			}
			else if ( contact->manifoldCount > 0 )
			{
				out[n++] = contact->manifolds[0].points[0].separation;
			}
			contact->flags |= b3_simRecycled;
		}
		for ( int p = 0; p < 4 && contact->manifoldCount > 0; ++p )
		{
			contact->manifolds[0].points[p].normalVelocity = -2.0f;
		}
		contact->flags &= ~b3_simRecycled;
	}
	b3DestroyWorld( worldId );
	return n;
}

// Hashes the nodes and the proxies of a tree. The slots above the used ones
// do not count, because the two libraries grow their arrays differently.
static int putTree( float* out, const b3DynamicTree* tree, int proxyEnd )
{
	uint64_t digest = digestWords( 14695981039346656037ull, tree->nodes, tree->nodeEnd * (int)sizeof( b3TreeNode ) );
	digest = digestWords( digest, tree->parents, tree->nodeEnd * (int)sizeof( int32_t ) );
	for ( int i = 0; i < proxyEnd; ++i )
	{
		const b3TreeProxy* proxy = tree->proxies + i;
		digest = digestWords( digest, &proxy->userData, sizeof( uint64_t ) );
		digest = digestWords( digest, &proxy->categoryBits, sizeof( uint64_t ) );
		digest = digestWords( digest, &proxy->node, sizeof( int32_t ) );
	}
	int n = putBits( out, digest );
	out[n++] = (float)tree->pairFreeList;
	out[n++] = (float)tree->dfsOrdered;
	return n;
}

// The boxes sit on a coarse grid, so that many costs are equal.
static b3AABB pickBox( int pick )
{
	b3Vec3 lower = { 0.75f * ( pick % 23 - 11 ), 0.75f * ( pick / 23 % 19 - 9 ), 0.75f * ( pick / 437 % 17 - 8 ) };
	b3Vec3 size = { 0.6f * ( pick / 7429 % 5 ), 0.6f * ( pick / 37145 % 4 ), 0.6f * ( 1 + pick / 148580 % 6 ) };
	return (b3AABB){ lower, b3Add( lower, size ) };
}

typedef struct TreeVisit
{
	const b3DynamicTree* tree;
	b3Vec3 point;
	uint64_t digest;
	int count, limit;
} TreeVisit;

static void recordVisit( TreeVisit* visit, int proxyId, uint64_t userData, float value )
{
	int32_t id = proxyId;
	visit->digest = digestWords( visit->digest, &id, sizeof( id ) );
	visit->digest = digestWords( visit->digest, &userData, sizeof( userData ) );
	visit->digest = digestWords( visit->digest, &value, sizeof( value ) );
	visit->count += 1;
}

static bool visitQuery( int proxyId, uint64_t userData, void* context )
{
	TreeVisit* visit = context;
	recordVisit( visit, proxyId, userData, 0.0f );
	return visit->count < visit->limit;
}

static float visitClosest( float best, int proxyId, uint64_t userData, void* context )
{
	TreeVisit* visit = context;
	recordVisit( visit, proxyId, userData, best );
	b3Vec3 center = b3AABB_Center( b3DynamicTree_GetAABB( visit->tree, proxyId ) );
	return proxyId % 5 == 0 ? best : b3DistanceSquared( center, visit->point );
}

static float visitCast( TreeVisit* visit, int proxyId, uint64_t userData, float maxFraction )
{
	recordVisit( visit, proxyId, userData, maxFraction );
	if ( visit->count >= visit->limit )
	{
		return 0.0f;
	}
	return proxyId % 4 == 0 ? -1.0f : proxyId % 4 == 1 ? 0.75f * maxFraction : maxFraction;
}

static float visitRay( const b3RayCastInput* input, int proxyId, uint64_t userData, void* context )
{
	return visitCast( context, proxyId, userData, input->maxFraction );
}

static float visitBox( const b3BoxCastInput* input, int proxyId, uint64_t userData, void* context )
{
	return visitCast( context, proxyId, userData, input->maxFraction );
}

// Changes and queries a tree in a random order. Two inputs select each
// operation and its boxes.
static int dynamicTree( float* out, const float* f, int count )
{
	b3DynamicTree tree = b3DynamicTree_Create( 0 );
	int ids[128];
	int idCount = 0, proxyEnd = 0, n = 0;
	for ( int i = 0; i < count; i += 2 )
	{
		int kind = (int)f[i], pick = (int)f[i + 1];
		b3AABB box = pickBox( pick );
		uint64_t bits = 1ull << pick % 4 | 1ull << pick / 4 % 4;
		if ( kind >= 24 )
		{
			b3AABB other = pickBox( pick / 3 );
			b3Vec3 delta = b3Sub( other.upperBound, box.lowerBound );
			TreeVisit visit = { &tree, box.lowerBound, 14695981039346656037ull, 0, pick % 9 == 0 ? 2 : 1000 };
			bool all = pick % 5 == 0;
			float value = 0.0f;
			b3TreeStats stats;
			if ( kind < 26 )
			{
				stats = b3DynamicTree_Query( &tree, b3AABB_Union( box, other ), bits, all, visitQuery, &visit );
			}
			else if ( kind < 28 )
			{
				value = pick % 2 ? 1000.0f : 4.0f;
				stats = b3DynamicTree_QueryClosest( &tree, visit.point, bits, all, visitClosest, &visit, &value );
			}
			else if ( kind < 30 )
			{
				b3RayCastInput input = { box.lowerBound, delta, pick % 4 ? 1.0f : 0.5f };
				stats = b3DynamicTree_RayCast( &tree, &input, bits, all, visitRay, &visit );
			}
			else
			{
				b3BoxCastInput input = { box, delta, pick % 4 ? 1.0f : 0.5f };
				stats = b3DynamicTree_BoxCast( &tree, &input, bits, all, visitBox, &visit );
			}
			out[n++] = (float)stats.nodeVisits;
			out[n++] = (float)stats.leafVisits;
			out[n++] = value;
			n += putBits( out + n, visit.digest );
			continue;
		}

		int slot = idCount == 0 ? 0 : pick % idCount;
		int id = idCount == 0 ? 0 : ids[slot];
		if ( kind < 10 || idCount == 0 )
		{
			id = b3CreateTreeProxyInternal( &tree, box, bits, (uint64_t)pick, pick % 3 == 0 );
			ids[idCount++] = id;
			proxyEnd = b3MaxInt( proxyEnd, id + 1 );
			out[n++] = (float)id;
		}
		else if ( kind < 13 )
		{
			b3DynamicTree_DestroyProxy( &tree, id );
			ids[slot] = ids[--idCount];
		}
		else if ( kind < 16 )
		{
			b3DynamicTree_MoveProxyInternal( &tree, id, box, pick % 2 == 0 );
		}
		else if ( kind < 18 )
		{
			b3DynamicTree_EnlargeProxy( &tree, id, b3AABB_Union( box, b3DynamicTree_GetAABB( &tree, id ) ) );
		}
		else if ( kind < 19 )
		{
			b3DynamicTree_SetCategoryBits( &tree, id, bits );
		}
		else if ( kind < 21 )
		{
			out[n++] = (float)b3DynamicTree_Rebuild( &tree, kind == 20 );
		}
		else if ( kind < 22 )
		{
			b3DynamicTree_ClearMoved( &tree );
		}
		else if ( tree.dfsOrdered )
		{
			for ( int j = 0; j < 3; ++j )
			{
				b3DynamicTree_MarkProxyMoved( &tree, ids[( pick + j ) % idCount], pickBox( pick / ( 1 + j ) ) );
			}
			b3DynamicTree_Refit( &tree );
		}
		n += putTree( out + n, &tree, proxyEnd );
	}
	out[n++] = (float)b3DynamicTree_GetProxyCount( &tree );
	out[n++] = (float)b3DynamicTree_GetHeight( &tree );
	out[n++] = b3DynamicTree_GetAreaRatio( &tree );
	n += put6( out + n, b3DynamicTree_GetRootBounds( &tree ) );
	b3DynamicTree_Destroy( &tree );
	return n;
}

static bool noTouch( b3ShapeId shapeIdA, b3ShapeId shapeIdB, b3Pos point, b3Vec3 normal, void* context )
{
	(void)shapeIdA, (void)shapeIdB, (void)point, (void)normal, (void)context;
	return false;
}

static bool pickPair( b3ShapeId shapeIdA, b3ShapeId shapeIdB, void* context )
{
	(void)context;
	return ( 7 * shapeIdA.index1 + 2 * shapeIdB.index1 ) % 4 != 0;
}

static void createPairShape( b3BodyId bodyId, int pick, bool fast )
{
	b3ShapeDef def = b3DefaultShapeDef();
	def.filter.categoryBits = 1ull << pick % 3;
	def.filter.maskBits = fast ? 0 : pick % 6 == 0 ? 3 : UINT64_MAX;
	def.filter.groupIndex = fast ? 0 : pick % 11 == 0 ? 1 : pick % 13 == 0 ? -2 : 0;
	def.enableCustomFiltering = pick % 4 == 0;
	def.enablePreSolveEvents = true;
	def.invokeContactCreation = pick % 5 != 0;
	b3Vec3 offset = { 0.3f * ( pick % 7 - 3 ), 0.0f, 0.0f };
	if ( pick % 2 )
	{
		b3Sphere sphere = { offset, 0.5f };
		b3CreateSphereShape( bodyId, &def, &sphere );
		return;
	}
	b3BoxHull box = b3MakeBoxHull( 0.3f, 0.6f, 0.9f );
	b3CreateHullShape( bodyId, &def, &box.base );
}

static b3BodyId createPairBody( b3WorldId worldId, int pick, bool fast )
{
	b3BodyDef def = b3DefaultBodyDef();
	def.type = pick % 5 < 3 ? b3_dynamicBody : pick % 5 == 3 ? b3_staticBody : b3_kinematicBody;
	def.isEnabled = pick % 19 != 0;
	def.isAwake = pick % 7 > 1;
	def.isBullet = pick % 3 == 0;
	def.position = (b3Vec3){ 0.6f * ( pick / 5 % 9 - 4 ), 0.6f * ( pick / 45 % 5 - 2 ), 0.6f * ( pick / 225 % 9 - 4 ) };
	float speed = fast ? 30.0f : 2.0f;
	def.linearVelocity = (b3Vec3){ speed * ( pick / 2025 % 7 - 3 ), speed * ( pick / 14175 % 7 - 3 ), speed };
	def.angularVelocity = (b3Vec3){ 1.0f, 2.0f, 3.0f };
	b3BodyId bodyId = b3CreateBody( worldId, &def );
	createPairShape( bodyId, pick / 7, fast );
	return bodyId;
}

// Hashes the fields that link the contacts. The contacts never touch, but the
// reference still updates their other fields.
static int putPairs( float* out, b3World* world )
{
	uint64_t digest = 14695981039346656037ull;
	for ( int i = 0; i < world->contacts.count; ++i )
	{
		const b3Contact* c = world->contacts.data + i;
		int32_t words[14] = { (int32_t)c->generation, c->contactId };
		if ( c->contactId != B3_NULL_INDEX )
		{
			int32_t links[] = { c->setIndex,		   c->localIndex,		c->shapeIdA,		 c->shapeIdB,
								c->encodedBodySimA,	   c->encodedBodySimB,	c->edges[0].bodyId,	 c->edges[0].prevKey,
								c->edges[0].nextKey,   c->edges[1].bodyId,	c->edges[1].prevKey, c->edges[1].nextKey };
			memcpy( words + 2, links, sizeof( links ) );
		}
		digest = digestWords( digest, words, sizeof( words ) );
	}
	int n = putBits( out, digest );
	out[n++] = (float)world->broadPhase.pairSet.count;
	return n;
}

// Steps bodies whose boxes overlap. The pre-solve callback keeps the shapes
// from touching, so that only the broad phase acts. With fast bodies, the
// filters reject every pair, and the bodies pass through each other.
static int broadPhase( float* out, const float* f, int count )
{
	bool fast = f[0] != 0.0f;
	b3WorldDef worldDef = b3DefaultWorldDef();
	worldDef.enableContinuous = fast;
	b3WorldId worldId = b3CreateWorld( &worldDef );
	b3World* world = b3GetWorldFromId( worldId );
	b3World_SetPreSolveCallback( worldId, noTouch, NULL );
	b3World_SetCustomFilterCallback( worldId, pickPair, NULL );

	b3BodyId bodies[128];
	int bodyCount = 0, stepCount = 0, n = 0;
	for ( int i = 1; i + 1 < count; i += 2 )
	{
		int kind = (int)f[i], pick = (int)f[i + 1];
		if ( kind < 4 || bodyCount == 0 )
		{
			bodies[bodyCount++] = createPairBody( worldId, pick, fast );
			continue;
		}
		b3BodyId target = bodies[pick % bodyCount];
		if ( kind < 13 )
		{
			// The bodies would fall asleep after half a second.
			if ( stepCount == 28 )
			{
				continue;
			}
			stepCount += 1;
			b3World_Step( worldId, pick % 6 == 0 ? 0.0f : 1.0f / 60.0f, 2 );
			for ( int j = 0; j < b3_bodyTypeCount; ++j )
			{
				// Every proxy has a shape.
				const b3DynamicTree* tree = world->broadPhase.trees + j;
				int proxyEnd = 0;
				for ( int k = 0; k < tree->proxyCapacity; ++k )
				{
					proxyEnd = tree->proxies[k].node != B3_NULL_INDEX ? k + 1 : proxyEnd;
				}
				n += putTree( out + n, tree, proxyEnd );
			}
			n += putPairs( out + n, world );
		}
		else if ( kind < 15 )
		{
			b3Vec3 p = { 0.6f * ( pick % 9 - 4 ), 0.6f * ( pick / 9 % 5 - 2 ), 0.6f * ( pick / 45 % 9 - 4 ) };
			if ( pick % 4 == 0 )
			{
				// The fat box still holds the shape.
				p = b3Add( b3Body_GetPosition( target ), (b3Vec3){ 0.001f, 0.0f, 0.0f } );
				b3Body_SetTransform( target, p, b3Body_GetRotation( target ) );
				continue;
			}
			b3Body_SetTransform( target, p, b3MakeQuatFromAxisAngle( b3Vec3_axisY, 0.1f * ( pick % 30 ) ) );
		}
		else if ( kind < 16 )
		{
			createPairShape( target, pick / 3, fast );
		}
		else if ( kind < 17 )
		{
			b3ShapeId shapes[64];
			int shapeCount = b3Body_GetShapes( target, shapes, 64 );
			if ( shapeCount > 0 )
			{
				b3DestroyShape( shapes[pick / 7 % shapeCount], true );
			}
		}
		else if ( kind < 18 )
		{
			b3Body_SetLinearVelocity( target, (b3Vec3){ 1.0f * ( pick % 9 - 4 ), 1.0f, 0.0f } );
		}
		else
		{
			b3DestroyBody( target );
			bodies[pick % bodyCount] = bodies[bodyCount - 1];
			bodyCount -= 1;
		}
	}
	n += putLinks( out + n, world );
	b3DestroyWorld( worldId );
	return n;
}

static uint64_t digestInt( uint64_t digest, int value )
{
	int32_t word = value;
	return digestWords( digest, &word, sizeof( word ) );
}

// Hashes the links of the bodies, the contacts, the islands, the solver sets
// and the graph colors, and the events. One hash for each shows where two
// worlds differ.
static int putIslands( float* out, b3World* world )
{
	uint64_t bodies = 14695981039346656037ull, contacts = bodies, islands = bodies, sets = bodies, colors = bodies;
	uint64_t events = bodies;
	for ( int i = 0; i < world->bodies.count; ++i )
	{
		const b3Body* b = world->bodies.data + i;
		bodies = digestInt( bodies, b->id );
		if ( b->id == B3_NULL_INDEX )
		{
			continue;
		}
		int words[] = { b->setIndex,	  b->localIndex,	 b->islandId,	 b->islandIndex,
						b->bodyMoveIndex, b->headContactKey, b->contactCount };
		bodies = digestWords( bodies, words, sizeof( words ) );
		bodies = digestWords( bodies, &b->sleepTime, sizeof( float ) );
	}
	for ( int i = 0; i < world->contacts.count; ++i )
	{
		const b3Contact* c = world->contacts.data + i;
		contacts = digestInt( contacts, c->contactId );
		if ( c->contactId == B3_NULL_INDEX )
		{
			continue;
		}
		// The port does not need the hint for the prefetch.
		int words[] = { c->setIndex,		c->localIndex,		c->colorIndex, c->islandId, c->islandIndex,
						c->encodedBodySimA, c->encodedBodySimB, (int)( c->flags & ~b3_simRecycleHint ), c->manifoldCount };
		contacts = digestWords( contacts, words, sizeof( words ) );
		for ( int j = 0; j < c->manifoldCount; ++j )
		{
			const b3Manifold* m = c->manifolds + j;
			contacts = digestInt( contacts, m->pointCount );
			for ( int k = 0; k < m->pointCount; ++k )
			{
				const b3ManifoldPoint* p = m->points + k;
				contacts = digestWords( contacts, &p->separation, sizeof( float ) );
				contacts = digestWords( contacts, &p->baseSeparation, sizeof( float ) );
				contacts = digestInt( contacts, (int)p->featureId );
				contacts = digestInt( contacts, p->persisted );
			}
		}
	}
	for ( int i = 0; i < world->islands.count; ++i )
	{
		const b3Island* island = world->islands.data + i;
		islands = digestInt( islands, island->setIndex );
		if ( island->setIndex == B3_NULL_INDEX )
		{
			continue;
		}
		int words[] = { island->localIndex, island->constraintRemoveCount, island->bodies.count, island->contacts.count };
		islands = digestWords( islands, words, sizeof( words ) );
		islands = digestWords( islands, island->bodies.data, island->bodies.count * (int)sizeof( int ) );
		islands = digestWords( islands, island->contacts.data, island->contacts.count * (int)sizeof( b3ContactLink ) );
	}
	islands = digestInt( islands, world->splitIslandId );
	for ( int i = 0; i < b3GetSolverSetCount( world ); ++i )
	{
		const b3SolverSet* set = b3GetSolverSet( world, i );
		int words[] = { set->setIndex, set->bodySims.count, set->contactIndices.count, set->islandSims.count };
		sets = digestWords( sets, words, sizeof( words ) );
		for ( int j = 0; j < set->bodySims.count; ++j )
		{
			sets = digestInt( sets, set->bodySims.data[j].bodyId );
		}
		sets = digestWords( sets, set->contactIndices.data, set->contactIndices.count * (int)sizeof( int ) );
		sets = digestWords( sets, set->islandSims.data, set->islandSims.count * (int)sizeof( b3IslandSim ) );
	}
	for ( int i = 0; i < B3_GRAPH_COLOR_COUNT; ++i )
	{
		const b3GraphColor* color = world->constraintGraph.colors + i;
		colors = digestInt( colors, color->convexContacts.count + color->contacts.count );
		colors = digestWords( colors, color->convexContacts.data, color->convexContacts.count * (int)sizeof( int ) );
		for ( int j = 0; j < color->contacts.count; ++j )
		{
			colors = digestInt( colors, color->contacts.data[j].contactId );
		}
		// The two libraries grow the bits in different steps.
		for ( int j = 0; j < (int)color->bodySet.blockCount; ++j )
		{
			if ( color->bodySet.bits[j] != 0 )
			{
				colors = digestInt( colors, j );
				colors = digestWords( colors, color->bodySet.bits + j, sizeof( uint64_t ) );
			}
		}
	}

	b3WorldId worldId = { world->worldId + 1, world->generation };
	b3ContactEvents contactEvents = b3World_GetContactEvents( worldId );
	for ( int i = 0; i < contactEvents.beginCount; ++i )
	{
		const b3ContactBeginTouchEvent* event = contactEvents.beginEvents + i;
		events = digestInt( events, event->shapeIdA.index1 );
		events = digestInt( events, event->shapeIdB.index1 );
		events = digestInt( events, event->contactId.index1 );
		events = digestInt( events, (int)event->contactId.generation );
	}
	for ( int i = 0; i < contactEvents.endCount; ++i )
	{
		const b3ContactEndTouchEvent* event = contactEvents.endEvents + i;
		events = digestInt( events, event->shapeIdA.index1 );
		events = digestInt( events, event->shapeIdB.index1 );
		events = digestInt( events, -event->contactId.index1 );
		events = digestInt( events, (int)event->contactId.generation );
	}
	b3BodyEvents bodyEvents = b3World_GetBodyEvents( worldId );
	for ( int i = 0; i < bodyEvents.moveCount; ++i )
	{
		events = digestInt( events, bodyEvents.moveEvents[i].bodyId.index1 );
		events = digestInt( events, bodyEvents.moveEvents[i].fellAsleep );
	}

	uint64_t digests[] = { bodies, contacts, islands, sets, colors, events };
	int n = 0;
	for ( int i = 0; i < 6; ++i )
	{
		n += putBits( out + n, digests[i] );
	}
	return n;
}

static void createIslandShape( b3BodyId bodyId, int pick, float size )
{
	// The solver cannot move a body without a mass, so the trace does not need
	// the solver.
	b3ShapeDef def = b3DefaultShapeDef();
	def.density = 0.0f;
	def.enableContactEvents = pick % 3 != 0;
	def.enableSpeculativeContact = pick % 11 != 0;
	if ( pick % 2 )
	{
		b3Sphere sphere = { b3Vec3_zero, 0.5f * size };
		b3CreateSphereShape( bodyId, &def, &sphere );
		return;
	}
	b3BoxHull box = b3MakeBoxHull( 0.4f * size, 0.5f * size, 0.6f * size );
	b3CreateHullShape( bodyId, &def, &box.base );
}

static b3Vec3 pickPlace( int pick, float spacing )
{
	return (b3Vec3){ spacing * ( pick % 7 - 3 ), spacing * ( pick / 7 % 5 - 2 ), spacing * ( pick / 35 % 7 - 3 ) };
}

static b3Vec3 pickVelocity( int pick )
{
	return pick % 3 ? b3Vec3_zero : (b3Vec3){ 0.1f * ( pick % 13 - 6 ), 0.1f * ( pick / 13 % 9 - 4 ), 0.0f };
}

// Steps bodies without a mass that begin and stop to touch, sleep and wake. A
// crowded world puts its bodies around a large one, which needs more contacts
// than there are colors. In the third kind of world, the others are static.
static int islands( float* out, const float* f, int count )
{
	bool crowded = f[0] != 0.0f;
	b3WorldDef worldDef = b3DefaultWorldDef();
	worldDef.enableContinuous = false;
	b3WorldId worldId = b3CreateWorld( &worldDef );
	b3World* world = b3GetWorldFromId( worldId );
	float spacing = crowded ? 0.45f : 0.7f;

	b3BodyId bodies[128];
	int bodyCount = 0, n = 0;
	for ( int i = 1; i + 1 < count; i += 2 )
	{
		int kind = (int)f[i], pick = (int)f[i + 1];
		if ( kind < 2 || bodyCount == 0 )
		{
			b3BodyDef def = b3DefaultBodyDef();
			def.type = bodyCount == 0 ? b3_dynamicBody : f[0] == 2.0f ? b3_staticBody : pick % 8 < 6 ? b3_dynamicBody : pick % 8 == 6 ? b3_staticBody : b3_kinematicBody;
			def.isAwake = pick % 9 != 0;
			def.enableSleep = pick % 31 != 0;
			def.enableContactRecycling = pick % 10 != 0;
			def.position = pickPlace( pick / 8, spacing );
			def.linearVelocity = pickVelocity( pick / 5 );
			def.angularVelocity = (b3Vec3){ 0.0f, def.linearVelocity.x, 0.0f };
			b3BodyId bodyId = b3CreateBody( worldId, &def );
			createIslandShape( bodyId, pick / 3, crowded && bodyCount == 0 ? 5.0f : 1.0f );
			bodies[bodyCount++] = bodyId;
			continue;
		}
		b3BodyId target = bodies[pick % bodyCount];
		if ( kind < 13 )
		{
			b3World_Step( worldId, pick % 10 == 0 ? 0.0f : 0.1f, 1 );
			n += putIslands( out + n, world );
		}
		else if ( kind < 14 )
		{
			b3Body_SetTransform( target, pickPlace( pick / 5, spacing ), b3Body_GetRotation( target ) );
		}
		else if ( kind < 16 )
		{
			b3Body_SetLinearVelocity( target, pickVelocity( pick / 7 ) );
			b3Body_SetAngularVelocity( target, b3Vec3_zero );
		}
		else if ( kind < 17 )
		{
			b3ShapeId shapes[64];
			int shapeCount = b3Body_GetShapes( target, shapes, 64 );
			if ( pick % 3 || shapeCount == 0 )
			{
				createIslandShape( target, pick / 3, 1.2f );
			}
			else
			{
				b3DestroyShape( shapes[pick / 7 % shapeCount], true );
			}
		}
		else if ( kind < 18 )
		{
			b3Body_SetAwake( target, pick % 3 == 0 );
		}
		else if ( kind < 19 )
		{
			b3World_EnableSleeping( worldId, pick % 4 != 0 );
		}
		else
		{
			b3DestroyBody( target );
			bodies[pick % bodyCount] = bodies[bodyCount - 1];
			bodyCount -= 1;
		}
	}
	n += putIslands( out + n, world );
	b3DestroyWorld( worldId );
	return n;
}

// Hashes the state of the world, the impulses and the hit events.
static int putImpulses( float* out, b3World* world )
{
	uint64_t impulses = 14695981039346656037ull, hits = impulses;
	for ( int i = 0; i < world->contacts.count; ++i )
	{
		const b3Contact* c = world->contacts.data + i;
		for ( int j = 0; c->contactId != B3_NULL_INDEX && j < c->manifoldCount; ++j )
		{
			const b3Manifold* m = c->manifolds + j;
			impulses = digestWords( impulses, &m->normal, sizeof( b3Vec3 ) );
			impulses = digestWords( impulses, &m->twistImpulse, sizeof( float ) );
			impulses = digestWords( impulses, &m->frictionImpulse, sizeof( b3Vec3 ) );
			impulses = digestWords( impulses, &m->rollingImpulse, sizeof( b3Vec3 ) );
			for ( int k = 0; k < m->pointCount; ++k )
			{
				float values[] = { m->points[k].normalImpulse, m->points[k].totalNormalImpulse, m->points[k].normalVelocity };
				impulses = digestWords( impulses, values, sizeof( values ) );
			}
		}
	}

	b3WorldId worldId = { world->worldId + 1, world->generation };
	b3ContactEvents events = b3World_GetContactEvents( worldId );
	for ( int i = 0; i < events.hitCount; ++i )
	{
		const b3ContactHitEvent* e = events.hitEvents + i;
		hits = digestInt( hits, e->shapeIdA.index1 );
		hits = digestInt( hits, e->shapeIdB.index1 );
		hits = digestInt( hits, e->contactId.index1 );
		hits = digestInt( hits, (int)e->userMaterialIdA );
		hits = digestInt( hits, (int)e->userMaterialIdB );
		hits = digestWords( hits, &e->point, sizeof( b3Vec3 ) );
		hits = digestWords( hits, &e->normal, sizeof( b3Vec3 ) );
		hits = digestWords( hits, &e->approachSpeed, sizeof( float ) );
		hits = digestWords( hits, &e->linearVelocityA, sizeof( b3Vec3 ) );
		hits = digestWords( hits, &e->angularVelocityA, sizeof( b3Vec3 ) );
		hits = digestWords( hits, &e->linearVelocityB, sizeof( b3Vec3 ) );
		hits = digestWords( hits, &e->angularVelocityB, sizeof( b3Vec3 ) );
	}
	int n = putBits( out, b3HashWorldState( world ) );
	n += putBits( out + n, impulses );
	return n + putBits( out + n, hits );
}

static void createSolverShape( b3BodyId bodyId, int pick, float size, bool continuous )
{
	b3ShapeDef def = b3DefaultShapeDef();
	def.enableCustomFiltering = continuous && pick % 5 == 0;
	def.enablePreSolveEvents = continuous && pick % 6 == 0;
	def.filter.groupIndex = continuous && pick % 7 == 0 ? -1 : 0;
	def.density = pick % 13 == 0 ? 50.0f : 1000.0f;
	def.enableContactEvents = true;
	def.enableHitEvents = pick % 4 == 0;
	def.baseMaterial.friction = 0.3f * ( pick % 5 );
	def.baseMaterial.restitution = pick % 3 == 0 ? 0.4f * ( pick % 4 ) : 0.0f;
	def.baseMaterial.rollingResistance = pick % 7 < 2 ? 0.1f : 0.0f;
	def.baseMaterial.tangentVelocity = pick % 11 == 0 ? (b3Vec3){ 2.0f, 0.5f, 1.0f } : b3Vec3_zero;
	def.baseMaterial.userMaterialId = (uint64_t)( pick % 100 );
	pick /= 8;
	if ( pick % 4 == 0 )
	{
		b3Sphere sphere = { { 0.1f * size, 0.0f, 0.0f }, 0.5f * size };
		b3CreateSphereShape( bodyId, &def, &sphere );
	}
	else if ( pick % 4 == 1 )
	{
		b3Capsule capsule = { { -0.3f * size, 0.0f, 0.0f }, { 0.3f * size, 0.0f, 0.0f }, 0.3f * size };
		b3CreateCapsuleShape( bodyId, &def, &capsule );
	}
	else
	{
		b3BoxHull box = b3MakeBoxHull( 0.5f * size, 0.4f * size, 0.6f * size );
		b3CreateHullShape( bodyId, &def, &box.base );
	}
}

// Steps bodies that fall on the ground, push each other, slide, roll and
// bounce. A crowded world puts them around a large sphere or box, so that
// some contacts get the overflow color. In the third kind of world, the others are
// static.
static bool pickHit( b3ShapeId shapeIdA, b3ShapeId shapeIdB, b3Pos point, b3Vec3 normal, void* context )
{
	(void)context;
	return ( shapeIdA.index1 + 3 * shapeIdB.index1 ) % 5 != 0 || point.x + normal.y > 0.5f;
}

static int contactSteps( float* out, const float* f, int count )
{
	// The kinds from 3 are the same worlds with continuous collision, where the
	// bodies are faster and the ground is thin.
	int worldKind = (int)f[0] % 3, settings = (int)f[1], subStepCount = (int)f[2];
	b3WorldDef worldDef = b3DefaultWorldDef();
	bool continuous = f[0] >= 3.0f;
	float speed = continuous ? 90.0f : 15.0f;
	worldDef.enableContinuous = continuous;
	worldDef.gravity = settings % 3 ? (b3Vec3){ 0.0f, -10.0f, 0.0f } : (b3Vec3){ 3.0f, -9.0f, 1.0f };
	worldDef.restitutionIterations = settings % 4;
	worldDef.enableRestitutionPropagation = settings % 5 == 0;
	worldDef.restitutionThreshold = settings % 7 ? 1.0f : 0.1f;
	worldDef.contactHertz = settings % 11 == 0 ? 0.0f : settings % 11 == 1 ? 5.0f : 30.0f;
	worldDef.contactDampingRatio = settings % 13 ? 10.0f : 0.5f;
	worldDef.contactSpeed = settings % 17 ? 3.0f : 0.2f;
	b3WorldId worldId = b3CreateWorld( &worldDef );
	b3World* world = b3GetWorldFromId( worldId );
	b3World_EnableWarmStarting( worldId, settings % 6 != 5 );
	if ( continuous )
	{
		b3World_SetPreSolveCallback( worldId, pickHit, NULL );
		b3World_SetCustomFilterCallback( worldId, pickPair, NULL );
	}

	b3BodyId bodies[128];
	int bodyCount = 0, n = 0;
	for ( int i = 3; i + 1 < count; i += 2 )
	{
		int kind = (int)f[i], pick = (int)f[i + 1];
		if ( kind < 2 || bodyCount == 0 )
		{
			b3BodyDef def = b3DefaultBodyDef();
			if ( bodyCount == 0 )
			{
				def.type = worldKind == 0 ? b3_staticBody : b3_dynamicBody;
				def.fixedRotation = settings % 8 == 5;
				bodies[bodyCount++] = b3CreateBody( worldId, &def );
				b3ShapeDef shapeDef = b3DefaultShapeDef();
				if ( worldKind == 0 )
				{
					b3BoxHull box = b3MakeBoxHull( 8.0f, continuous ? 0.05f : 1.0f, 8.0f );
					b3CreateHullShape( bodies[0], &shapeDef, &box.base );
				}
				else
				{
					shapeDef.enableHitEvents = settings % 2 == 0;
					if ( settings % 3 == 0 )
					{
						b3BoxHull box = b3MakeBoxHull( 2.2f, 2.0f, 2.1f );
						b3CreateHullShape( bodies[0], &shapeDef, &box.base );
					}
					else
					{
						b3Sphere sphere = { b3Vec3_zero, 2.5f };
						b3CreateSphereShape( bodies[0], &shapeDef, &sphere );
					}
				}
				continue;
			}
			def.type = worldKind == 2 ? b3_staticBody : pick % 16 ? b3_dynamicBody : b3_kinematicBody;
			def.fixedRotation = pick % 9 == 0;
			def.position = pickPlace( pick / 16, worldKind ? 0.8f : 1.0f );
			def.position.y += worldKind ? 0.0f : 3.5f;
			def.rotation = b3NormalizeQuat( (b3Quat){ { 0.3f * ( pick % 5 ), 0.2f * ( pick % 3 ), 0.1f * ( pick % 7 ) }, 1.0f } );
			def.gravityScale = continuous && pick % 3 == 0 ? 4.0f : 1.0f;
			def.isBullet = continuous && pick % 5 < 2;
			def.safetyFactor = continuous && pick % 4 == 0 ? 0.1f : def.safetyFactor;
			def.linearVelocity = b3MulSV( speed, pickVelocity( continuous ? 3 * ( pick / 5 ) : pick / 5 ) );
			def.angularVelocity = b3MulSV( 10.0f, pickVelocity( pick / 7 ) );
			bodies[bodyCount] = b3CreateBody( worldId, &def );
			createSolverShape( bodies[bodyCount++], pick / 3, 1.0f, continuous );
			continue;
		}
		b3BodyId target = bodies[pick % bodyCount];
		if ( kind < 13 )
		{
			for ( int j = 0; j <= pick % 4; ++j )
			{
				b3World_Step( worldId, pick % 40 < 4 ? 0.0f : pick % 40 < 10 ? 1.0f / 30.0f : 1.0f / 60.0f, subStepCount );
			}
			n += putImpulses( out + n, world );
			n += putIslands( out + n, world );
		}
		else if ( kind < 15 )
		{
			b3Body_SetLinearVelocity( target, b3MulSV( speed, pickVelocity( 3 * ( pick / 7 ) ) ) );
		}
		else if ( kind < 16 )
		{
			b3Body_SetTransform( target, pickPlace( pick / 5, 1.0f ), b3Body_GetRotation( target ) );
		}
		else if ( kind < 17 )
		{
			createSolverShape( target, pick / 3, 1.2f, continuous );
		}
		else if ( kind < 18 && continuous )
		{
			b3Body_SetBullet( target, pick % 3 != 0 );
			b3World_EnableContinuous( worldId, pick % 8 != 0 );
		}
		else if ( kind < 19 )
		{
			// Only continuous collision sets this flag.
			target = pick % 2 ? bodies[0] : target;
			b3GetBodySim( world, b3GetBodyFullId( world, target ) )->flags |= b3_hadTimeOfImpact;
		}
		else if ( pick % bodyCount != 0 )
		{
			b3DestroyBody( target );
			bodies[pick % bodyCount] = bodies[bodyCount - 1];
			bodyCount -= 1;
		}
	}
	b3DestroyWorld( worldId );
	return n;
}

// Returns one of n numbers that start at low.
static float pickNumber( int pick, int divisor, int n, float low, float step )
{
	return low + step * ( pick / divisor % n );
}

static b3Quat pickRotation( int pick )
{
	return b3NormalizeQuat( (b3Quat){ { pickNumber( pick, 1, 5, -0.4f, 0.2f ), pickNumber( pick, 5, 3, -0.3f, 0.3f ),
										pickNumber( pick, 15, 7, -0.9f, 0.3f ) },
									  1.0f } );
}

// Most joints start at rest. The others must pull their bodies together first.
// The worlds of drawSteps and drawJoints also draw themselves.
static bool draws;
static uint64_t drawDigest;
static int drawCount;
static intptr_t userShapeCount;

static void logDraw( int tag, b3HexColor color )
{
	drawCount += 1;
	drawDigest = digestInt( digestInt( drawDigest, tag ), (int)color );
}

static void* createUserShape( const b3DebugShape* debugShape, void* context )
{
	(void)context;
	userShapeCount += 1;
	drawDigest = digestInt( digestInt( drawDigest, debugShape->shapeId.index1 ), (int)debugShape->type );
	return (void*)userShapeCount;
}

static void destroyUserShape( void* userShape, void* context )
{
	(void)context;
	drawDigest = digestInt( drawDigest, -(int)(intptr_t)userShape );
}

static void drawTraceShape( void* userShape, b3WorldTransform transform, b3HexColor color, void* context )
{
	(void)context;
	logDraw( 1, color );
	drawDigest = digestInt( drawDigest, (int)(intptr_t)userShape );
	drawDigest = digestWords( drawDigest, &transform, sizeof( transform ) );
}

static void drawTraceSegment( b3Pos p1, b3Pos p2, b3HexColor color, void* context )
{
	(void)context;
	logDraw( 2, color );
	drawDigest = digestWords( digestWords( drawDigest, &p1, sizeof( p1 ) ), &p2, sizeof( p2 ) );
}

static void drawTraceTransform( b3WorldTransform transform, void* context )
{
	(void)context;
	logDraw( 3, 0 );
	drawDigest = digestWords( drawDigest, &transform, sizeof( transform ) );
}

static void drawTracePoint( b3Pos p, float size, b3HexColor color, void* context )
{
	(void)context;
	logDraw( 4, color );
	drawDigest = digestWords( digestWords( drawDigest, &p, sizeof( p ) ), &size, sizeof( size ) );
}

static void drawTraceBounds( b3AABB box, b3HexColor color, void* context )
{
	(void)context;
	logDraw( 5, color );
	drawDigest = digestWords( drawDigest, &box, sizeof( box ) );
}

static void drawTraceBox( b3Vec3 extents, b3WorldTransform transform, b3HexColor color, void* context )
{
	(void)context;
	logDraw( 6, color );
	drawDigest = digestWords( digestWords( drawDigest, &extents, sizeof( extents ) ), &transform, sizeof( transform ) );
}

static void drawTraceString( b3Pos p, const char* text, b3HexColor color, void* context )
{
	(void)context;
	logDraw( 7, color );
	drawDigest = digestWords( digestWords( drawDigest, &p, sizeof( p ) ), text, (int)strlen( text ) );
}

static b3WorldDef makeTraceWorldDef( void )
{
	b3WorldDef def = b3DefaultWorldDef();
	if ( draws )
	{
		drawDigest = 14695981039346656037ull;
		userShapeCount = 0;
		def.createDebugShape = createUserShape;
		def.destroyDebugShape = destroyUserShape;
	}
	return def;
}

// Draws a world and writes what the callbacks got since the last time.
static int putDrawing( float* out, b3WorldId worldId, b3World* world, int pick )
{
	for ( int i = 0; i < world->bodies.count; ++i )
	{
		b3Body* body = world->bodies.data + i;
		if ( body->id != B3_NULL_INDEX && i % 3 )
		{
			char name[16];
			snprintf( name, sizeof( name ), "body %d", i );
			b3Body_SetName( b3MakeBodyId( world, i ), name );
		}
	}

	b3DebugDraw draw = b3DefaultDebugDraw();
	draw.DrawShapeFcn = drawTraceShape;
	draw.DrawSegmentFcn = drawTraceSegment;
	draw.DrawTransformFcn = drawTraceTransform;
	draw.DrawPointFcn = drawTracePoint;
	draw.DrawBoundsFcn = drawTraceBounds;
	draw.DrawBoxFcn = drawTraceBox;
	draw.DrawStringFcn = drawTraceString;
	draw.drawShapes = pick & 1;
	draw.drawJoints = pick & 6;
	draw.drawJointExtras = pick & 8;
	draw.drawBounds = pick & 16;
	draw.drawMass = pick & 32;
	draw.drawSleep = pick & 64;
	draw.drawBodyNames = pick & 128;
	draw.drawContacts = pick & 0x300;
	draw.drawAnchorA = pick & 0x400;
	draw.drawGraphColors = ( pick & 0x1800 ) == 0;
	draw.drawIslands = pick & 0x2000;
	draw.drawContactNormals = ( pick >> 14 ) % 5 == 0;
	draw.drawContactForces = ( pick >> 14 ) % 5 < 3;
	draw.drawContactFeatures = ( pick >> 14 ) % 5 == 3;
	draw.forceScale = pickNumber( pick, 7, 3, 0.001f, 0.1f );
	draw.jointScale = pickNumber( pick, 11, 4, 0.0f, 0.7f );
	if ( pick % 13 == 0 )
	{
		draw.drawingBounds = (b3AABB){ { -1.0f, -2.0f, -1.0f }, { 2.0f, 1.0f, 1.5f } };
	}
	drawCount = 0;
	b3World_Draw( worldId, &draw, pick % 17 == 0 ? 2 : B3_DEFAULT_MASK_BITS );
	out[0] = (float)drawCount;
	int n = 1 + putBits( out + 1, drawDigest );
	drawDigest = 14695981039346656037ull;
	return n;
}

static void pickJoint( b3JointDef* def, b3BodyId bodyIdA, b3BodyId bodyIdB, int pick )
{
	def->bodyIdA = bodyIdA;
	def->bodyIdB = bodyIdB;
	def->userData = (void*)(intptr_t)pick;
	def->localFrameA.p = b3MulSV( 0.2f, pickPlace( pick / 3, 1.0f ) );
	def->localFrameA.q = pick % 5 == 0 ? b3Quat_identity : pickRotation( pick / 11 );
	if ( pick % 8 == 0 )
	{
		def->localFrameB.p = b3MulSV( 0.1f, pickPlace( pick / 17, 1.0f ) );
		def->localFrameB.q = pickRotation( pick / 19 );
	}
	else
	{
		b3Transform frame = b3MulTransforms( b3Body_GetTransform( bodyIdA ), def->localFrameA );
		def->localFrameB = b3InvMulTransforms( b3Body_GetTransform( bodyIdB ), frame );
		def->localFrameB.q = b3NormalizeQuat( def->localFrameB.q );
	}
	def->forceThreshold = pick % 3 == 0 ? pickNumber( pick, 7, 9, 0.0f, 600.0f ) : FLT_MAX;
	def->torqueThreshold = pick % 7 == 0 ? pickNumber( pick, 9, 9, 0.0f, 150.0f ) : FLT_MAX;
	def->constraintHertz = pick % 11 == 0 ? pickNumber( pick, 13, 5, 0.0f, 30.0f ) : 60.0f;
	def->constraintDampingRatio = pick % 13 == 0 ? pickNumber( pick, 11, 4, 1.0f, 1.0f ) : 2.0f;
	def->collideConnected = pick % 9 < 3;
	if ( draws )
	{
		def->drawScale = pickNumber( pick, 3, 4, 0.5f, 0.6f );
	}
}

static b3JointId createTraceJoint( b3WorldId worldId, b3BodyId bodyIdA, b3BodyId bodyIdB, int pick, int part )
{
	bool spring = part % 2 == 0, limit = part / 2 % 3 != 0, motor = part / 6 % 3 == 0;
	float hertz = pickNumber( part, 18, 5, 0.0f, 2.5f ), damping = pickNumber( part, 90, 4, 0.0f, 0.5f );
	float lower = pickNumber( part, 23, 5, -1.0f, 0.25f ), upper = pickNumber( part, 29, 6, 0.0f, 0.25f );
	float strength = pickNumber( part, 31, 6, 0.0f, 400.0f ), speed = pickNumber( part, 37, 5, -4.0f, 2.0f );
	switch ( pick % 13 )
	{
		case 0:
		{
			b3DistanceJointDef def = b3DefaultDistanceJointDef();
			pickJoint( &def.base, bodyIdA, bodyIdB, pick / 13 );
			// Two anchors at one point have no axis.
			def.base.localFrameB.p = b3Vec3_zero;
			def.length = pickNumber( part, 41, 6, 0.3f, 0.3f );
			def.enableSpring = part % 4 != 0;
			def.hertz = hertz;
			def.dampingRatio = damping;
			def.lowerSpringForce = part % 5 == 0 ? -strength : -FLT_MAX;
			def.upperSpringForce = part % 7 == 0 ? 0.5f * strength : FLT_MAX;
			def.enableLimit = limit;
			def.minLength = 1.0f + lower;
			def.maxLength = part % 11 == 0 ? def.minLength : 1.0f + upper;
			def.enableMotor = motor;
			def.maxMotorForce = 4.0f * strength;
			def.motorSpeed = speed;
			return b3CreateDistanceJoint( worldId, &def );
		}
		case 1:
		{
			b3FilterJointDef def = b3DefaultFilterJointDef();
			pickJoint( &def.base, bodyIdA, bodyIdB, pick / 13 );
			return b3CreateFilterJoint( worldId, &def );
		}
		case 2:
		{
			b3PrismaticJointDef def = b3DefaultPrismaticJointDef();
			pickJoint( &def.base, bodyIdA, bodyIdB, pick / 13 );
			def.enableSpring = spring;
			def.hertz = hertz;
			def.dampingRatio = damping;
			def.targetTranslation = 0.5f * speed;
			def.enableLimit = limit;
			def.lowerTranslation = lower;
			def.upperTranslation = upper;
			def.enableMotor = motor;
			def.maxMotorForce = 4.0f * strength;
			def.motorSpeed = speed;
			return b3CreatePrismaticJoint( worldId, &def );
		}
		case 3:
		{
			b3RevoluteJointDef def = b3DefaultRevoluteJointDef();
			pickJoint( &def.base, bodyIdA, bodyIdB, pick / 13 );
			def.enableSpring = spring;
			def.hertz = hertz;
			def.dampingRatio = damping;
			def.targetAngle = speed;
			def.maxSpringTorque = part % 5 == 0 ? strength : FLT_MAX;
			def.enableLimit = limit;
			def.lowerAngle = part % 13 == 0 ? upper : lower;
			def.upperAngle = part % 13 == 0 ? 4.0f * lower : upper;
			def.enableMotor = motor;
			def.maxMotorTorque = strength;
			def.motorSpeed = 2.0f * speed;
			return b3CreateRevoluteJoint( worldId, &def );
		}
		case 4:
		{
			b3SphericalJointDef def = b3DefaultSphericalJointDef();
			pickJoint( &def.base, bodyIdA, bodyIdB, pick / 13 );
			def.enableSpring = spring;
			def.hertz = hertz;
			def.dampingRatio = damping;
			def.targetRotation = pickRotation( part / 43 );
			def.enableConeLimit = part % 5 < 3;
			def.coneAngle = upper;
			def.enableTwistLimit = limit;
			def.lowerTwistAngle = lower;
			def.upperTwistAngle = upper;
			def.enableMotor = motor;
			def.maxMotorTorque = strength;
			def.motorVelocity = (b3Vec3){ speed, upper, lower };
			return b3CreateSphericalJoint( worldId, &def );
		}
		case 5:
		{
			b3MotorJointDef def = b3DefaultMotorJointDef();
			pickJoint( &def.base, bodyIdA, bodyIdB, pick / 13 );
			def.linearVelocity = (b3Vec3){ speed, upper, lower };
			def.maxVelocityForce = motor ? 4.0f * strength : 0.0f;
			def.angularVelocity = (b3Vec3){ lower, speed, upper };
			def.maxVelocityTorque = part % 3 == 0 ? strength : 0.0f;
			def.linearHertz = hertz;
			def.linearDampingRatio = damping;
			def.maxSpringForce = spring ? 8.0f * strength : 0.0f;
			def.angularHertz = hertz;
			def.angularDampingRatio = 0.5f * damping;
			def.maxSpringTorque = limit ? 2.0f * strength : 0.0f;
			return b3CreateMotorJoint( worldId, &def );
		}
		case 6:
		{
			b3ParallelJointDef def = b3DefaultParallelJointDef();
			pickJoint( &def.base, bodyIdA, bodyIdB, pick / 13 );
			def.hertz = hertz;
			def.dampingRatio = damping;
			def.maxTorque = spring ? strength : FLT_MAX;
			return b3CreateParallelJoint( worldId, &def );
		}
		case 7:
		{
			b3MotionLockJointDef def = b3DefaultMotionLockJointDef();
			pickJoint( &def.base, bodyIdA, bodyIdB, pick / 13 );
			if ( part % 3 == 0 )
			{
				// An anchor at the center of mass cannot turn body B.
				def.base.localFrameB.p = b3Vec3_zero;
			}
			def.lockLinearX = spring;
			def.lockLinearY = limit;
			def.lockLinearZ = part % 5 < 3;
			def.lockAngularXY = part % 7 < 4;
			return b3CreateMotionLockJoint( worldId, &def );
		}
		case 8:
		{
			b3WheelJointDef def = b3DefaultWheelJointDef();
			// An odd number starts the joint at rest. Its mass is too old for a wheel
			// that is far from its axis, which tears the world apart.
			pickJoint( &def.base, bodyIdA, bodyIdB, pick / 13 | 1 );
			def.base.forceThreshold = 4.0f * strength;
			def.base.torqueThreshold = 0.5f * strength;
			def.enableSuspensionSpring = spring;
			def.suspensionHertz = hertz;
			def.suspensionDampingRatio = damping;
			def.enableSuspensionLimit = limit;
			def.lowerSuspensionLimit = lower;
			def.upperSuspensionLimit = upper;
			def.enableSpinMotor = motor;
			def.maxSpinTorque = strength;
			def.spinSpeed = 2.0f * speed;
			def.enableSteering = part % 5 < 3;
			def.steeringHertz = 2.0f * hertz;
			def.steeringDampingRatio = damping;
			def.targetSteeringAngle = 0.5f * speed;
			def.maxSteeringTorque = strength;
			def.enableSteeringLimit = part % 7 < 4;
			def.lowerSteeringLimit = lower;
			def.upperSteeringLimit = upper;
			return b3CreateWheelJoint( worldId, &def );
		}
		case 9:
		{
			b3MoverJointDef def = b3DefaultMoverJointDef();
			pickJoint( &def.base, bodyIdA, bodyIdB, pick / 13 );
			def.linearVelocity = (b3Vec3){ speed, upper, lower };
			def.maxForce = 4.0f * strength;
			return b3CreateMoverJoint( worldId, &def );
		}
		case 10:
		{
			b3PogoJointDef def = b3DefaultPogoJointDef();
			pickJoint( &def.base, bodyIdA, bodyIdB, pick / 13 );
			def.normal = b3RotateVector( pickRotation( part / 43 ), b3Vec3_axisY );
			def.hertz = hertz;
			def.dampingRatio = damping;
			def.restLength = upper;
			def.maxTensionForce = spring ? strength : 0.0f;
			def.maxCompressionForce = 4.0f * strength;
			def.impulse = 2.0f * lower;
			def.velocity = speed;
			return b3CreatePogoJoint( worldId, &def );
		}
		case 11:
		{
			b3TireJointDef def = b3DefaultTireJointDef();
			pickJoint( &def.base, bodyIdA, bodyIdB, pick / 13 );
			b3Quat rotationB = b3Body_GetRotation( bodyIdB );
			if ( part % 5 > 0 )
			{
				// The suspension points up, more or less.
				b3Quat up = { { 0.0f, 0.0f, 1.0f }, 1.0f };
				up = b3MulQuat( part % 5 > 2 ? b3Quat_identity : pickRotation( part / 47 ), b3NormalizeQuat( up ) );
				def.base.localFrameB.q = b3NormalizeQuat( b3InvMulQuat( rotationB, up ) );
				def.normal = b3RotateVector( pickRotation( part % 25 < 5 ? part / 53 : 37 ), b3Vec3_axisY );
			}
			def.radius = pickNumber( part, 41, 5, 0.0f, 0.1f );
			def.halfWidth = part % 3 == 0 ? 0.5f * def.radius : 0.0f;
			def.maxSuspensionLength = pickNumber( part, 7, 5, 0.0f, 0.1f );
			def.restLength = part % 4 == 0 ? 0.5f + upper : part % 4 == 1 ? 0.5f * def.maxSuspensionLength : def.maxSuspensionLength;
			// Lift the mount, so that the suspension has any length.
			b3Vec3 lift = { 0.0f, def.radius + pickNumber( part, 11, 9, -0.1f, 0.075f ), 0.0f };
			def.base.localFrameB.p = b3Add( def.base.localFrameB.p, b3InvRotateVector( rotationB, lift ) );
			def.suspensionHertz = hertz;
			def.suspensionDampingRatio = damping;
			def.bumpDampingRatio = 0.5f * damping;
			def.maxSuspensionForce = limit ? 8.0f * strength : FLT_MAX;
			def.bumpStopHertz = spring ? 0.0f : 2.0f * hertz;
			def.bumpStopDampingRatio = damping;
			def.lateralFriction = pickNumber( part, 13, 4, 0.0f, 0.3f );
			def.rollingFriction = pickNumber( part, 17, 4, 0.0f, 0.3f );
			def.rollingResistance = pickNumber( part, 19, 3, 0.0f, 0.02f );
			def.brakeForce = motor ? 2.0f * strength : 0.0f;
			def.tireForceHeight = upper;
			def.suspensionImpulse = 2.0f * lower + 1.0f;
			def.stopImpulse = lower;
			def.lateralImpulse = 0.25f * speed;
			def.rollingImpulse = -0.5f * speed;
			return b3CreateTireJoint( worldId, &def );
		}
		default:
		{
			b3WeldJointDef def = b3DefaultWeldJointDef();
			pickJoint( &def.base, bodyIdA, bodyIdB, pick / 13 );
			def.linearHertz = spring ? hertz : 0.0f;
			def.linearDampingRatio = damping;
			def.angularHertz = limit ? 2.0f * hertz : 0.0f;
			def.angularDampingRatio = 0.5f * damping;
			return b3CreateWeldJoint( worldId, &def );
		}
	}
}

// Calls one of the functions that change a joint.
static void changeTraceJoint( b3JointId id, int pick, int part )
{
	float value = pickNumber( part, 3, 7, 0.0f, 0.25f ), other = pickNumber( part, 23, 9, -1.0f, 0.25f );
	bool flag = part % 2 == 0;
	b3Transform frame = { b3MulSV( 0.1f, pickPlace( part, 1.0f ) ), pickRotation( part / 3 ) };
	switch ( pick % 20 )
	{
		case 0:
			b3Joint_SetLocalFrameA( id, frame );
			return;
		case 1:
			b3Joint_SetLocalFrameB( id, frame );
			return;
		case 2:
			b3Joint_SetConstraintTuning( id, 40.0f * value, 1.0f + value );
			return;
		case 3:
			b3Joint_SetForceThreshold( id, 1000.0f * value );
			b3Joint_SetTorqueThreshold( id, 300.0f * value );
			return;
		default:
			break;
	}
	int function = pick / 20;
	switch ( b3Joint_GetType( id ) )
	{
		case b3_moverJoint:
			b3MoverJoint_SetLinearVelocity( id, (b3Vec3){ 3.0f * other, value, other } );
			b3MoverJoint_SetMaxVelocityForce( id, 2000.0f * value );
			return;
		case b3_pogoJoint:
			switch ( function % 4 )
			{
				case 0:
					b3PogoJoint_SetRestLength( id, value );
					return;
				case 1:
					b3PogoJoint_SetSpringHertz( id, 4.0f * value );
					b3PogoJoint_SetSpringDampingRatio( id, value );
					return;
				case 2:
					b3PogoJoint_SetMaxTensionForce( id, 1000.0f * value );
					b3PogoJoint_SetMaxCompressionForce( id, 4000.0f * value );
					return;
				default:
					b3PogoJoint_SetNormal( id, b3RotateVector( frame.q, b3Vec3_axisY ) );
					return;
			}
		case b3_tireJoint:
			if ( flag )
			{
				b3TireJoint_SetContact( id, frame.p, b3RotateVector( frame.q, b3Vec3_axisY ) );
			}
			else
			{
				b3TireJoint_SetBrakeForce( id, 1000.0f * value );
			}
			return;
		case b3_distanceJoint:
			switch ( function % 9 )
			{
				case 0:
					b3DistanceJoint_SetLength( id, other + 0.5f );
					return;
				case 1:
					b3DistanceJoint_EnableSpring( id, flag );
					return;
				case 2:
					b3DistanceJoint_SetSpringForceRange( id, -1000.0f * value, 500.0f * value );
					return;
				case 3:
					b3DistanceJoint_SetSpringHertz( id, 4.0f * value );
					return;
				case 4:
					b3DistanceJoint_SetSpringDampingRatio( id, value );
					return;
				case 5:
					b3DistanceJoint_EnableLimit( id, flag );
					return;
				case 6:
					b3DistanceJoint_SetLengthRange( id, value, other );
					return;
				case 7:
					b3DistanceJoint_EnableMotor( id, flag );
					return;
				default:
					b3DistanceJoint_SetMotorSpeed( id, 3.0f * other );
					b3DistanceJoint_SetMaxMotorForce( id, 2000.0f * value );
					return;
			}
		case b3_prismaticJoint:
			switch ( function % 7 )
			{
				case 0:
					b3PrismaticJoint_EnableSpring( id, flag );
					return;
				case 1:
					b3PrismaticJoint_SetSpringHertz( id, 4.0f * value );
					b3PrismaticJoint_SetSpringDampingRatio( id, value );
					return;
				case 2:
					b3PrismaticJoint_SetTargetTranslation( id, other );
					return;
				case 3:
					b3PrismaticJoint_EnableLimit( id, flag );
					return;
				case 4:
					b3PrismaticJoint_SetLimits( id, value, other );
					return;
				case 5:
					b3PrismaticJoint_EnableMotor( id, flag );
					return;
				default:
					b3PrismaticJoint_SetMotorSpeed( id, 3.0f * other );
					b3PrismaticJoint_SetMaxMotorForce( id, 2000.0f * value );
					return;
			}
		case b3_revoluteJoint:
			switch ( function % 7 )
			{
				case 0:
					b3RevoluteJoint_EnableSpring( id, flag );
					return;
				case 1:
					b3RevoluteJoint_SetSpringHertz( id, 4.0f * value );
					b3RevoluteJoint_SetSpringDampingRatio( id, value );
					return;
				case 2:
					b3RevoluteJoint_SetTargetAngle( id, 3.0f * other );
					b3RevoluteJoint_SetMaxSpringTorque( id, 800.0f * value );
					return;
				case 3:
					b3RevoluteJoint_EnableLimit( id, flag );
					return;
				case 4:
					b3RevoluteJoint_SetLimits( id, value, 4.0f * other );
					return;
				case 5:
					b3RevoluteJoint_EnableMotor( id, flag );
					return;
				default:
					b3RevoluteJoint_SetMotorSpeed( id, 5.0f * other );
					b3RevoluteJoint_SetMaxMotorTorque( id, 800.0f * value );
					return;
			}
		case b3_sphericalJoint:
			switch ( function % 9 )
			{
				case 0:
					b3SphericalJoint_EnableSpring( id, flag );
					return;
				case 1:
					b3SphericalJoint_SetSpringHertz( id, 4.0f * value );
					b3SphericalJoint_SetSpringDampingRatio( id, value );
					return;
				case 2:
					b3SphericalJoint_SetTargetRotation( id, frame.q );
					return;
				case 3:
					b3SphericalJoint_EnableConeLimit( id, flag );
					return;
				case 4:
					b3SphericalJoint_SetConeLimit( id, value );
					return;
				case 5:
					b3SphericalJoint_EnableTwistLimit( id, flag );
					return;
				case 6:
					b3SphericalJoint_SetTwistLimits( id, value, 4.0f * other );
					return;
				case 7:
					b3SphericalJoint_EnableMotor( id, flag );
					return;
				default:
					b3SphericalJoint_SetMotorVelocity( id, (b3Vec3){ other, 3.0f * other, value } );
					b3SphericalJoint_SetMaxMotorTorque( id, 800.0f * value );
					return;
			}
		case b3_motorJoint:
			switch ( function % 6 )
			{
				case 0:
					b3MotorJoint_SetLinearVelocity( id, (b3Vec3){ other, 3.0f * other, value } );
					b3MotorJoint_SetAngularVelocity( id, (b3Vec3){ 3.0f * other, value, other } );
					return;
				case 1:
					b3MotorJoint_SetMaxVelocityForce( id, 2000.0f * value );
					return;
				case 2:
					b3MotorJoint_SetMaxVelocityTorque( id, 800.0f * value );
					return;
				case 3:
					b3MotorJoint_SetLinearHertz( id, 4.0f * value );
					b3MotorJoint_SetLinearDampingRatio( id, value );
					return;
				case 4:
					b3MotorJoint_SetAngularHertz( id, 4.0f * value );
					b3MotorJoint_SetAngularDampingRatio( id, value );
					return;
				default:
					b3MotorJoint_SetMaxSpringForce( id, 4000.0f * value );
					b3MotorJoint_SetMaxSpringTorque( id, 1000.0f * value );
					return;
			}
		case b3_parallelJoint:
			if ( flag )
			{
				b3ParallelJoint_SetSpringHertz( id, 4.0f * value );
				b3ParallelJoint_SetSpringDampingRatio( id, value );
			}
			else
			{
				b3ParallelJoint_SetMaxTorque( id, 800.0f * value );
			}
			return;
		case b3_motionLockJoint:
			if ( function % 4 == 3 )
			{
				b3MotionLockJoint_EnableAngularLock( id, flag );
			}
			else
			{
				b3MotionLockJoint_EnableLinearLock( id, function % 4, flag );
			}
			return;
		case b3_wheelJoint:
			switch ( function % 10 )
			{
				case 0:
					b3WheelJoint_EnableSuspension( id, flag );
					return;
				case 1:
					b3WheelJoint_SetSuspensionHertz( id, 4.0f * value );
					b3WheelJoint_SetSuspensionDampingRatio( id, value );
					return;
				case 2:
					b3WheelJoint_EnableSuspensionLimit( id, flag );
					return;
				case 3:
					b3WheelJoint_SetSuspensionLimits( id, b3MinFloat( value, other ), b3MaxFloat( value, other ) );
					return;
				case 4:
					b3WheelJoint_EnableSpinMotor( id, flag );
					return;
				case 5:
					b3WheelJoint_SetSpinMotorSpeed( id, 5.0f * other );
					b3WheelJoint_SetMaxSpinTorque( id, 800.0f * value );
					return;
				case 6:
					b3WheelJoint_EnableSteering( id, flag );
					return;
				case 7:
					b3WheelJoint_SetSteeringHertz( id, 4.0f * value );
					b3WheelJoint_SetSteeringDampingRatio( id, value );
					b3WheelJoint_SetMaxSteeringTorque( id, 800.0f * value );
					b3WheelJoint_SetTargetSteeringAngle( id, 3.0f * other );
					return;
				case 8:
					b3WheelJoint_EnableSteeringLimit( id, flag );
					return;
				default:
					b3WheelJoint_SetSteeringLimits( id, b3MinFloat( value, other ), b3MaxFloat( value, other ) );
					return;
			}
		case b3_weldJoint:
			if ( flag )
			{
				b3WeldJoint_SetLinearHertz( id, 4.0f * value );
				b3WeldJoint_SetLinearDampingRatio( id, value );
			}
			else
			{
				b3WeldJoint_SetAngularHertz( id, 4.0f * value );
				b3WeldJoint_SetAngularDampingRatio( id, value );
			}
			return;
		default:
			return;
	}
}

// Hashes the links of the joints, what their functions return and the events.
static int putJoints( float* out, b3World* world )
{
	uint64_t links = 14695981039346656037ull, values = links, events = links;
	b3WorldId worldId = { world->worldId + 1, world->generation };
	for ( int i = 0; i < world->joints.count; ++i )
	{
		const b3Joint* j = world->joints.data + i;
		links = digestInt( links, j->generation );
		links = digestInt( links, j->jointId );
		if ( j->jointId == B3_NULL_INDEX )
		{
			continue;
		}
		int words[] = { j->setIndex,		 j->localIndex,		  j->colorIndex,	   j->islandId,
						j->islandIndex,		 j->edges[0].bodyId,  j->edges[0].prevKey, j->edges[0].nextKey,
						j->edges[1].bodyId,	 j->edges[1].prevKey, j->edges[1].nextKey };
		links = digestWords( links, words, sizeof( words ) );

		b3JointId id = { i + 1, world->worldId, j->generation };
		b3Vec3 force = b3Joint_GetConstraintForce( id ), torque = b3Joint_GetConstraintTorque( id );
		float numbers[9] = { b3Joint_GetLinearSeparation( id ), b3Joint_GetAngularSeparation( id ) };
		switch ( b3Joint_GetType( id ) )
		{
			case b3_distanceJoint:
				numbers[2] = b3DistanceJoint_GetCurrentLength( id );
				numbers[3] = b3DistanceJoint_GetMotorForce( id );
				break;
			case b3_prismaticJoint:
				numbers[2] = b3PrismaticJoint_GetTranslation( id );
				numbers[3] = b3PrismaticJoint_GetMotorForce( id );
				numbers[4] = b3PrismaticJoint_GetSpeed( id );
				break;
			case b3_revoluteJoint:
				numbers[2] = b3RevoluteJoint_GetAngle( id );
				numbers[3] = b3RevoluteJoint_GetMotorTorque( id );
				break;
			case b3_sphericalJoint:
				numbers[2] = b3SphericalJoint_GetConeAngle( id );
				numbers[3] = b3SphericalJoint_GetTwistAngle( id );
				torque = b3Add( torque, b3SphericalJoint_GetMotorTorque( id ) );
				break;
			case b3_wheelJoint:
				numbers[2] = b3WheelJoint_GetSpinSpeed( id );
				numbers[3] = b3WheelJoint_GetSpinTorque( id );
				numbers[4] = b3WheelJoint_GetSteeringAngle( id );
				numbers[5] = b3WheelJoint_GetSteeringTorque( id );
				break;
			case b3_pogoJoint:
				numbers[2] = b3PogoJoint_GetCurrentLength( id );
				numbers[3] = b3PogoJoint_GetCurrentSpeed( id );
				numbers[4] = b3PogoJoint_GetImpulse( id );
				break;
			case b3_tireJoint:
				numbers[0] = b3TireJoint_IsSaturated( id );
				numbers[1] = b3TireJoint_GetSuspensionLength( id );
				numbers[2] = b3TireJoint_GetNormalForce( id );
				numbers[3] = b3TireJoint_GetLateralForce( id );
				numbers[4] = b3TireJoint_GetRollingForce( id );
				numbers[5] = b3TireJoint_GetSuspensionImpulse( id );
				numbers[6] = b3TireJoint_GetStopImpulse( id );
				numbers[7] = b3TireJoint_GetLateralImpulse( id );
				numbers[8] = b3TireJoint_GetRollingImpulse( id );
				torque = b3TireJoint_GetNormal( id );
				break;
			default:
				break;
		}
		values = digestWords( values, &force, sizeof( force ) );
		values = digestWords( values, &torque, sizeof( torque ) );
		values = digestWords( values, numbers, sizeof( numbers ) );
	}
	for ( int i = 0; i < world->bodies.count; ++i )
	{
		const b3Body* b = world->bodies.data + i;
		if ( b->id != B3_NULL_INDEX )
		{
			links = digestInt( links, b->headJointKey );
			links = digestInt( links, b->jointCount );
		}
	}
	for ( int i = 0; i < world->islands.count; ++i )
	{
		const b3Island* island = world->islands.data + i;
		if ( island->setIndex != B3_NULL_INDEX )
		{
			links = digestInt( links, island->joints.count );
			links = digestWords( links, island->joints.data, island->joints.count * (int)sizeof( b3JointLink ) );
		}
	}
	for ( int i = 0; i < b3GetSolverSetCount( world ); ++i )
	{
		const b3SolverSet* set = b3GetSolverSet( world, i );
		links = digestInt( links, set->jointSims.count );
		for ( int j = 0; j < set->jointSims.count; ++j )
		{
			links = digestInt( links, set->jointSims.data[j].jointId );
		}
	}
	for ( int i = 0; i < B3_GRAPH_COLOR_COUNT; ++i )
	{
		const b3GraphColor* color = world->constraintGraph.colors + i;
		links = digestInt( links, color->jointSims.count );
		for ( int j = 0; j < color->jointSims.count; ++j )
		{
			links = digestInt( links, color->jointSims.data[j].jointId );
		}
	}
	b3JointEvents jointEvents = b3World_GetJointEvents( worldId );
	for ( int i = 0; i < jointEvents.count; ++i )
	{
		events = digestInt( events, jointEvents.jointEvents[i].jointId.index1 );
		events = digestInt( events, (int)(intptr_t)jointEvents.jointEvents[i].userData );
	}
	int n = putBits( out, links );
	n += putBits( out + n, values );
	return n + putBits( out + n, events );
}

// A joint with a bad definition can tear the world apart. The test stops before
// the numbers overflow.
static bool isTornApart( b3World* world )
{
	const b3SolverSet* set = b3GetSolverSet( world, b3_awakeSet );
	for ( int i = 0; i < set->bodyStates.count; ++i )
	{
		const b3BodyState* state = set->bodyStates.data + i;
		// A number that is not valid also fails this test.
		if ( !( b3LengthSquared( state->angularVelocity ) <= 1.0e6f && b3LengthSquared( state->linearVelocity ) <= 1.0e6f ) )
		{
			return true;
		}
	}
	return false;
}

// Steps bodies that joints connect. The first kind of world has a ground, the
// second one puts the bodies around a large one, so that some joints get the
// overflow color, and the third one has no gravity and many bodies that sleep.
static int jointSteps( float* out, const float* f, int count )
{
	int worldKind = (int)f[0], settings = (int)f[1], subStepCount = (int)f[2];
	b3WorldDef worldDef = makeTraceWorldDef();
	worldDef.enableContinuous = settings % 2 == 0;
	worldDef.gravity = worldKind == 2 ? b3Vec3_zero : (b3Vec3){ 0.5f, -10.0f, 0.0f };
	b3WorldId worldId = b3CreateWorld( &worldDef );
	b3World* world = b3GetWorldFromId( worldId );
	b3World_EnableWarmStarting( worldId, settings % 7 != 5 );

	b3BodyId bodies[128];
	b3JointId joints[128];
	int bodyCount = 0, jointCount = 0, n = 0;
	for ( int i = 3; i + 2 < count; i += 3 )
	{
		int kind = (int)f[i], pick = (int)f[i + 1], part = (int)f[i + 2];
		if ( bodyCount == 0 )
		{
			b3BodyDef def = b3DefaultBodyDef();
			def.type = worldKind == 1 ? b3_dynamicBody : b3_staticBody;
			def.position.y = worldKind == 1 ? 0.0f : -4.0f;
			bodies[bodyCount++] = b3CreateBody( worldId, &def );
			b3ShapeDef shapeDef = b3DefaultShapeDef();
			b3BoxHull box = worldKind == 1 ? b3MakeBoxHull( 1.0f, 1.2f, 1.1f ) : b3MakeBoxHull( 8.0f, 1.0f, 8.0f );
			b3CreateHullShape( bodies[0], &shapeDef, &box.base );
			continue;
		}
		if ( kind == 0 )
		{
			b3BodyDef def = b3DefaultBodyDef();
			def.type = pick % 16 == 0 ? b3_kinematicBody : pick % 16 == 1 ? b3_staticBody : b3_dynamicBody;
			def.fixedRotation = part % 9 == 0;
			def.isEnabled = part % 23 != 0;
			def.isAwake = worldKind == 2 ? part % 4 == 0 : part % 31 != 0;
			def.isBullet = part % 6 == 0;
			def.position = pickPlace( pick / 16, 0.7f );
			def.rotation = pickRotation( part / 5 );
			def.linearVelocity = worldKind == 2 ? b3Vec3_zero : b3MulSV( part % 11 == 0 ? 90.0f : 10.0f, pickVelocity( part / 7 ) );
			def.angularVelocity = worldKind == 2 ? b3Vec3_zero : b3MulSV( 10.0f, pickVelocity( part / 13 ) );
			bodies[bodyCount] = b3CreateBody( worldId, &def );
			createSolverShape( bodies[bodyCount++], part / 3, 0.6f, false );
			continue;
		}
		b3BodyId target = bodies[pick % bodyCount];
		if ( kind == 1 )
		{
			b3BodyId other = worldKind == 1 && part % 3 ? bodies[0] : bodies[part % bodyCount];
			if ( bodyCount < 128 && !B3_ID_EQUALS( target, other ) )
			{
				joints[jointCount++] = createTraceJoint( worldId, target, other, pick / 7, part / 3 );
			}
			continue;
		}
		if ( kind < 10 )
		{
			float timeStep = pick % 40 < 2 ? 0.0f : pick % 40 < 20 ? 1.0f / 30.0f : 1.0f / 60.0f;
			for ( int j = 0; j <= part % 12; ++j )
			{
				b3World_Step( worldId, timeStep, subStepCount );
				if ( isTornApart( world ) )
				{
					b3DestroyWorld( worldId );
					return n;
				}
			}
			n += putImpulses( out + n, world );
			n += putIslands( out + n, world );
			n += putJoints( out + n, world );
			n += draws ? putDrawing( out + n, worldId, world, pick / 40 ) : 0;
			continue;
		}
		if ( kind == 10 )
		{
			b3Body_SetLinearVelocity( target, b3MulSV( 10.0f, pickVelocity( 3 * ( part / 7 ) ) ) );
		}
		else if ( kind == 11 )
		{
			b3Body_SetTransform( target, pickPlace( part / 5, 0.7f ), b3Body_GetRotation( target ) );
		}
		else if ( kind == 12 )
		{
			b3Body_SetAwake( target, part % 3 == 0 );
		}
		else if ( kind == 13 )
		{
			b3World_EnableSleeping( worldId, part % 4 != 0 );
		}
		else if ( kind == 14 && pick % bodyCount != 0 )
		{
			b3DestroyBody( target );
			bodies[pick % bodyCount] = bodies[bodyCount - 1];
			bodyCount -= 1;
			for ( int j = jointCount - 1; j >= 0; --j )
			{
				if ( !b3Joint_IsValid( joints[j] ) )
				{
					joints[j] = joints[--jointCount];
				}
			}
		}
		else if ( kind > 14 && jointCount > 0 )
		{
			b3JointId joint = joints[pick % jointCount];
			if ( kind == 15 )
			{
				b3DestroyJoint( joint, part % 2 == 0 );
				joints[pick % jointCount] = joints[jointCount - 1];
				jointCount -= 1;
			}
			for ( int j = 0; j < 6 && kind > 15; ++j )
			{
				joint = joints[( pick + j ) % jointCount];
				if ( kind == 16 )
				{
					b3Joint_SetCollideConnected( joint, ( part + j ) % 2 == 0 );
				}
				else if ( kind == 17 )
				{
					b3Joint_WakeBodies( joint );
				}
				else
				{
					changeTraceJoint( joint, pick / 3 + 7 * j, part + j );
				}
			}
		}
	}
	b3DestroyWorld( worldId );
	return n;
}

// Collects what a query gives to its callback.
typedef struct QueryLog
{
	uint64_t digest;
	int count;

	// mode picks the results of the callback.
	int mode;

	b3CollisionPlane planes[8];
	int planeCount;
} QueryLog;

static void logHit( QueryLog* log, b3ShapeId shapeId, b3Pos point, b3Vec3 normal, float fraction, uint64_t materialId,
					int triangleIndex, int childIndex )
{
	log->count += 1;
	log->digest = digestInt( log->digest, shapeId.index1 );
	log->digest = digestWords( log->digest, &point, sizeof( point ) );
	log->digest = digestWords( log->digest, &normal, sizeof( normal ) );
	log->digest = digestWords( log->digest, &fraction, sizeof( fraction ) );
	log->digest = digestInt( log->digest, (int)materialId );
	log->digest = digestInt( log->digest, triangleIndex );
	log->digest = digestInt( log->digest, childIndex );
}

static bool logOverlap( b3ShapeId shapeId, void* context )
{
	QueryLog* log = context;
	log->count += 1;
	log->digest = digestInt( log->digest, shapeId.index1 );
	return log->mode != 3 || log->count % 2 == 0;
}

static float logCast( b3ShapeId shapeId, b3Pos point, b3Vec3 normal, float fraction, uint64_t materialId, int triangleIndex,
					  int childIndex, void* context )
{
	QueryLog* log = context;
	logHit( log, shapeId, point, normal, fraction, materialId, triangleIndex, childIndex );
	switch ( log->mode )
	{
		case 0:
			return fraction;
		case 1:
			return 1.0f;
		case 2:
			return log->count % 2 ? -1.0f : fraction;
		case 3:
			return log->count == 2 ? 0.0f : 1.0f;
		default:
			return log->count % 2 ? 0.5f + 0.5f * fraction : 1.0f;
	}
}

static void logPlane( QueryLog* log, b3ShapeId shapeId, const b3PlaneResult* r )
{
	log->digest = digestInt( log->digest, shapeId.index1 );
	log->digest = digestWords( log->digest, &r->plane, sizeof( r->plane ) );
	log->digest = digestWords( log->digest, &r->point, sizeof( r->point ) );
	if ( log->planeCount < 8 )
	{
		int i = log->planeCount++;
		float limit = ( i + log->mode ) % 3 ? FLT_MAX : 0.05f;
		log->planes[i] = (b3CollisionPlane){ r->plane, limit, 1.0f, ( i + log->mode ) % 4 != 0 };
	}
}

static bool logPlanes( b3ShapeId shapeId, const b3PlaneResult* planes, int planeCount, void* context )
{
	QueryLog* log = context;
	log->count += planeCount;
	for ( int i = 0; i < planeCount; ++i )
	{
		logPlane( log, shapeId, planes + i );
	}
	return log->mode != 3 || log->count % 2 == 0;
}

static bool pickMoverShape( b3ShapeId shapeId, void* context )
{
	QueryLog* log = context;
	log->digest = digestInt( log->digest, shapeId.index1 );
	return shapeId.index1 % 4 != 1;
}

static int putLog( float* out, const QueryLog* log )
{
	out[0] = (float)log->count;
	return 1 + putBits( out + 1, log->digest );
}

static int putStats( float* out, b3TreeStats stats )
{
	out[0] = (float)stats.nodeVisits;
	out[1] = (float)stats.leafVisits;
	return 2;
}

static int putBodyCast( float* out, b3BodyCastResult r )
{
	QueryLog log = { .digest = 14695981039346656037ull };
	logHit( &log, r.shapeId, r.point, r.normal, r.fraction, r.userMaterialId, r.triangleIndex, r.iterations );
	out[0] = (float)r.hit;
	return 1 + putLog( out + 1, &log );
}

static void createQueryShape( b3BodyId bodyId, int pick )
{
	b3ShapeDef def = b3DefaultShapeDef();
	def.filter.categoryBits = 1ull << ( pick % 3 );
	def.filter.maskBits = pick % 5 ? B3_DEFAULT_MASK_BITS : 2;
	def.explosionScale = 0.5f * ( pick % 4 );
	def.baseMaterial.userMaterialId = (uint64_t)( pick % 100 );
	pick /= 7;
	float size = 0.6f + 0.3f * ( pick % 4 );
	b3Vec3 offset = b3MulSV( 0.2f, pickPlace( pick / 4, 1.0f ) );
	if ( pick % 3 == 0 )
	{
		b3Sphere sphere = { offset, 0.5f * size };
		b3CreateSphereShape( bodyId, &def, &sphere );
	}
	else if ( pick % 3 == 1 )
	{
		b3Capsule capsule = { { -0.4f * size, 0.0f, 0.0f }, offset, 0.3f * size };
		b3CreateCapsuleShape( bodyId, &def, &capsule );
	}
	else
	{
		b3BoxHull box = b3MakeOffsetBoxHull( 0.5f * size, 0.4f * size, 0.6f * size, offset );
		b3CreateHullShape( bodyId, &def, &box.base );
	}
}

// Asks a world of mixed bodies every kind of question, between steps,
// explosions and moves.
static int worldQueries( float* out, const float* f, int count )
{
	b3WorldDef worldDef = b3DefaultWorldDef();
	worldDef.gravity = b3Vec3_zero;
	b3WorldId worldId = b3CreateWorld( &worldDef );
	b3World* world = b3GetWorldFromId( worldId );
	b3BodyId bodies[64];
	int bodyCount = 0, n = 0;
	for ( int i = 0; i + 7 < count; i += 8 )
	{
		int kind = (int)f[i], pick = (int)f[i + 1];
		b3Vec3 origin = get3( f + i + 2 ), translation = get3( f + i + 5 );
		if ( kind == 0 )
		{
			b3BodyDef def = b3DefaultBodyDef();
			def.type = pick % 4 == 0 ? b3_staticBody : pick % 4 == 1 ? b3_kinematicBody : b3_dynamicBody;
			def.position = origin;
			def.rotation = pickRotation( pick / 3 );
			def.linearVelocity = b3MulSV( 0.5f, translation );
			b3BodyId bodyId = b3CreateBody( worldId, &def );
			bodies[bodyCount++] = bodyId;
			for ( int j = 0; j < ( pick / 4 % 8 == 0 ? 0 : 1 + pick / 32 % 3 ); ++j )
			{
				createQueryShape( bodyId, pick / ( 5 + j ) );
			}
			continue;
		}

		QueryLog log = { .digest = 14695981039346656037ull, .mode = pick / 13 % 5 };
		b3QueryFilter filter = b3DefaultQueryFilter();
		filter.maskBits = pick % 4 ? B3_DEFAULT_MASK_BITS : 1ull << ( pick / 4 % 3 );
		filter.categoryBits = pick % 3 ? B3_DEFAULT_CATEGORY_BITS : 1;

		b3BoxHull box = b3MakeBoxHull( 0.5f, 0.3f, 0.4f );
		int pointCount = pick % 5 == 0 ? 1 : pick % 5 == 1 ? 2 : 8;
		b3ShapeProxy proxy = { box.boxPoints, pointCount, pick % 7 < 3 ? 0.2f : 0.0f };
		b3Capsule mover = { { 0.05f * ( pick % 6 ), -0.4f, 0.0f }, { 0.0f, 0.4f, 0.1f }, pick % 11 ? 0.3f : 0.0f };

		b3BodyId target = bodies[pick / 11 % bodyCount];
		b3Transform pose = b3Body_GetTransform( target );
		if ( pick % 3 == 0 )
		{
			pose.p = b3Add( pose.p, b3MulSV( 0.1f, translation ) );
			pose.q = pickRotation( pick / 17 );
		}
		float maxFraction = pick % 8 ? 1.0f : 0.4f;

		switch ( kind )
		{
			case 1:
				for ( int j = 0; j <= pick % 4; ++j )
				{
					b3World_Step( worldId, 1.0f / 60.0f, 4 );
				}
				break;

			case 2:
			{
				b3AABB aabb = { b3Min( origin, b3Add( origin, translation ) ), b3Max( origin, b3Add( origin, translation ) ) };
				n += putStats( out + n, b3World_OverlapAABB( worldId, aabb, filter, logOverlap, &log ) );
				break;
			}

			case 3:
				n += putStats( out + n, b3World_OverlapShape( worldId, origin, &proxy, filter, logOverlap, &log ) );
				break;

			case 4:
				n += putStats( out + n, b3World_CastRay( worldId, origin, translation, filter, logCast, &log ) );
				break;

			case 5:
			{
				b3RayResult r = b3World_CastRayClosest( worldId, origin, translation, filter );
				logHit( &log, r.shapeId, r.point, r.normal, r.fraction, r.userMaterialId, r.triangleIndex, r.childIndex );
				n += putStats( out + n, (b3TreeStats){ r.nodeVisits, r.leafVisits } );
				out[n++] = (float)r.hit;
				break;
			}

			case 6:
				n += putStats( out + n, b3World_CastShape( worldId, origin, &proxy, translation, filter, logCast, &log ) );
				break;

			case 7:
				out[n++] = b3World_CastMover( worldId, origin, &mover, translation, filter, pick % 2 ? pickMoverShape : NULL, &log );
				break;

			case 8:
			case 9:
			{
				if ( kind == 8 )
				{
					b3World_CollideMover( worldId, origin, &mover, filter, logPlanes, &log );
				}
				else
				{
					// Start near the body, so that the two touch.
					origin = b3Add( pose.p, b3MulSV( 0.15f, origin ) );
					b3BodyPlaneResult results[8];
					int resultCount = b3Body_CollideMover( target, results, 8, origin, &mover, filter, pose );
					for ( int j = 0; j < resultCount; ++j )
					{
						log.count += 1;
						logPlane( &log, results[j].shapeId, &results[j].result );
					}
				}
				b3PlaneSolverResult r = b3SolvePlanes( b3MulSV( 0.1f, translation ), log.planes, log.planeCount );
				n += put3( out + n, r.delta );
				out[n++] = (float)r.iterationCount;
				n += put3( out + n, b3ClipVector( translation, log.planes, log.planeCount ) );
				for ( int j = 0; j < log.planeCount; ++j )
				{
					log.digest = digestWords( log.digest, &log.planes[j].push, sizeof( float ) );
				}
				break;
			}

			case 10:
				translation = b3MulAdd( b3Sub( pose.p, origin ), 0.2f, translation );
				n += putBodyCast( out + n, b3Body_CastRay( target, origin, translation, filter, maxFraction, pose ) );
				break;

			case 11:
				translation = b3MulAdd( b3Sub( pose.p, origin ), 0.2f, translation );
				n += putBodyCast( out + n, b3Body_CastShape( target, origin, &proxy, translation, filter, maxFraction,
															 pick % 2 == 0, pose ) );
				break;

			case 12:
				origin = b3Add( pose.p, b3MulSV( 0.6f, origin ) );
				out[n++] = (float)b3Body_OverlapShape( target, origin, &proxy, filter, pose );
				break;

			case 13:
			{
				b3Transform pose2 = { b3MulAdd( pose.p, 0.2f, translation ), pickRotation( pick / 19 ) };
				translation = b3MulAdd( b3Sub( pose.p, origin ), 0.1f, translation );
				b3BodyTOIResult r = b3Body_TimeOfImpactMover( target, origin, &mover, translation, filter, pose, pose2 );
				n += put3( out + n, r.point );
				n += put3( out + n, r.normal );
				out[n++] = r.fraction;
				out[n++] = (float)r.shapeId.index1;
				break;
			}

			case 14:
			{
				if ( pick % 2 )
				{
					// Inside more than one shape.
					origin = b3Add( b3Body_GetPosition( target ), b3MulSV( 0.1f, origin ) );
				}
				b3Vec3 point;
				out[n++] = b3Body_GetClosestPoint( target, &point, origin );
				n += put3( out + n, point );
				b3ShapeId shapeIds[3];
				int shapeCount = b3Body_GetShapes( target, shapeIds, 3 );
				translation = b3MulAdd( b3Sub( b3Body_GetPosition( target ), origin ), 0.2f, translation );
				for ( int j = 0; j < shapeCount; ++j )
				{
					n += put3( out + n, b3Shape_GetClosestPoint( shapeIds[j], origin ) );
					b3WorldCastOutput r = b3Shape_RayCast( shapeIds[j], origin, translation );
					n += put3( out + n, r.point );
					n += put3( out + n, r.normal );
					out[n++] = r.fraction;
					out[n++] = (float)r.hit;
				}
				break;
			}

			case 15:
			{
				b3ExplosionDef def = b3DefaultExplosionDef();
				def.maskBits = filter.maskBits;
				def.position = pick % 5 ? origin : b3Body_GetWorldCenter( target );
				def.radius = 0.5f * ( pick % 4 );
				def.falloff = 0.7f * ( pick / 4 % 3 );
				def.impulsePerArea = pick % 7 ? 500.0f : -300.0f;
				if ( pick % 2 )
				{
					b3Body_SetAwake( target, false );
					def.position = b3Add( b3Body_GetPosition( target ), b3MulSV( 0.5f, origin ) );
				}
				b3World_Explode( worldId, &def );
				out[n++] = (float)b3World_GetAwakeBodyCount( worldId );
				n += putBits( out + n, b3HashWorldState( world ) );
				break;
			}

			case 16:
				b3Body_SetAwake( target, pick % 5 == 0 );
				break;

			default:
				b3Body_SetTransform( target, origin, pickRotation( pick / 23 ) );
				break;
		}
		n += putLog( out + n, &log );
	}
	out[n++] = (float)b3World_GetAwakeBodyCount( worldId );
	n += putBits( out + n, b3HashWorldState( world ) );
	b3DestroyWorld( worldId );
	return n;
}

// Writes the events of the last step and the overlaps of every sensor.
static int putSensors( float* out, b3WorldId worldId, b3World* world )
{
	uint64_t events = 14695981039346656037ull, overlaps = events;
	b3SensorEvents e = b3World_GetSensorEvents( worldId );
	for ( int i = 0; i < e.beginCount; ++i )
	{
		events = digestInt( events, e.beginEvents[i].sensorShapeId.index1 );
		events = digestInt( events, e.beginEvents[i].sensorShapeId.generation );
		events = digestInt( events, e.beginEvents[i].visitorShapeId.index1 );
		events = digestInt( events, e.beginEvents[i].visitorShapeId.generation );
	}
	for ( int i = 0; i < e.endCount; ++i )
	{
		events = digestInt( events, e.endEvents[i].sensorShapeId.index1 );
		events = digestInt( events, e.endEvents[i].sensorShapeId.generation );
		events = digestInt( events, e.endEvents[i].visitorShapeId.index1 );
		events = digestInt( events, e.endEvents[i].visitorShapeId.generation );
	}
	for ( int i = 0; i < world->shapes.count; ++i )
	{
		const b3Shape* shape = world->shapes.data + i;
		if ( shape->id == B3_NULL_INDEX )
		{
			continue;
		}
		b3ShapeId shapeId = { i + 1, world->worldId, shape->generation };
		b3ShapeId visitorIds[64];
		int count = b3Shape_GetSensorData( shapeId, visitorIds, 64 );
		overlaps = digestInt( overlaps, shape->sensorIndex );
		overlaps = digestInt( overlaps, count );
		for ( int j = 0; j < count; ++j )
		{
			overlaps = digestInt( overlaps, visitorIds[j].index1 );
			overlaps = digestInt( overlaps, visitorIds[j].generation );
		}
	}
	int n = 0;
	out[n++] = (float)e.beginCount;
	out[n++] = (float)e.endCount;
	n += putBits( out + n, events );
	n += putBits( out + n, overlaps );
	return n + putBits( out + n, b3HashWorldState( world ) );
}

// A thin shape lets a fast body pass it in one step.
static void createSensorShape( b3BodyId bodyId, int pick )
{
	b3ShapeDef def = b3DefaultShapeDef();
	def.isSensor = pick % 5 < 2;
	def.enableSensorEvents = pick % 11 != 0;
	def.enableCustomFiltering = pick % 13 == 0;
	def.enablePreSolveEvents = pick % 17 == 0;
	def.filter.categoryBits = 1ull << ( pick % 3 );
	def.filter.maskBits = pick % 7 ? B3_DEFAULT_MASK_BITS : 3;
	def.filter.groupIndex = pick % 19 < 6 ? 1 : pick % 19 < 9 ? -1 : 0;
	pick /= 11;
	float size = 0.5f + 0.4f * ( pick % 4 );
	pick /= 4;
	if ( pick % 4 == 0 )
	{
		b3Sphere sphere = { { 0.1f * ( pick % 5 ), 0.0f, 0.0f }, 0.4f * size };
		b3CreateSphereShape( bodyId, &def, &sphere );
	}
	else if ( pick % 4 == 1 )
	{
		b3Capsule capsule = { { -0.4f * size, 0.0f, 0.0f }, { 0.4f * size, 0.0f, 0.0f }, 0.2f * size };
		b3CreateCapsuleShape( bodyId, &def, &capsule );
	}
	else
	{
		b3BoxHull box = b3MakeBoxHull( size, pick % 4 == 2 ? 0.05f : 0.5f * size, size );
		b3CreateHullShape( bodyId, &def, &box.base );
	}
}

// Moves bodies through sensors, and changes the shapes between the steps.
static int sensorSteps( float* out, const float* f, int count )
{
	int settings = (int)f[0];
	b3WorldDef worldDef = b3DefaultWorldDef();
	worldDef.gravity = settings % 3 ? b3Vec3_zero : (b3Vec3){ 0.0f, -10.0f, 0.0f };
	worldDef.enableContinuous = settings % 5 != 0;
	b3WorldId worldId = b3CreateWorld( &worldDef );
	b3World* world = b3GetWorldFromId( worldId );
	b3World_SetPreSolveCallback( worldId, pickHit, NULL );
	b3World_SetCustomFilterCallback( worldId, pickPair, NULL );
	b3BodyId bodies[128];
	int bodyCount = 0, n = 0;
	for ( int i = 1; i + 1 < count; i += 2 )
	{
		int kind = (int)f[i], pick = (int)f[i + 1];
		if ( kind == 0 || bodyCount == 0 )
		{
			b3BodyDef def = b3DefaultBodyDef();
			def.type = pick % 4 == 0 ? b3_staticBody : pick % 4 == 1 ? b3_kinematicBody : b3_dynamicBody;
			def.position = pickPlace( pick / 4, 0.6f );
			def.rotation = pick % 3 ? b3Quat_identity : pickRotation( pick / 5 );
			def.linearVelocity = b3MulSV( pick % 5 ? 10.0f : 120.0f, pickVelocity( 3 * ( pick / 7 ) ) );
			def.isBullet = pick % 9 < 3;
			bodies[bodyCount] = b3CreateBody( worldId, &def );
			for ( int j = 0; j <= pick / 9 % 2; ++j )
			{
				createSensorShape( bodies[bodyCount], pick / ( 2 + j ) );
			}
			bodyCount += 1;
			continue;
		}
		b3BodyId target = bodies[pick % bodyCount];
		b3ShapeId shapeIds[16];
		int shapeCount = b3Body_GetShapes( target, shapeIds, 16 );
		b3ShapeId shapeId = shapeCount ? shapeIds[pick / 7 % shapeCount] : b3_nullShapeId;
		if ( kind < 10 )
		{
			for ( int j = 0; j <= pick % 3; ++j )
			{
				b3World_Step( worldId, pick % 10 ? 1.0f / 60.0f : 0.0f, 4 );
				n += putSensors( out + n, worldId, world );
			}
		}
		else if ( kind < 12 )
		{
			b3Body_SetTransform( target, pickPlace( pick / 5, 0.6f ), b3Body_GetRotation( target ) );
		}
		else if ( kind < 14 )
		{
			b3Body_SetLinearVelocity( target, b3MulSV( 120.0f, pickVelocity( 3 * ( pick / 7 ) ) ) );
		}
		else if ( kind == 14 )
		{
			createSensorShape( target, pick / 3 );
		}
		else if ( kind == 15 && shapeCount > 0 )
		{
			b3Shape_EnableSensorEvents( shapeId, !b3Shape_AreSensorEventsEnabled( shapeId ) );
		}
		else if ( kind == 16 && shapeCount > 0 )
		{
			// A new shape often takes the slot at once.
			b3DestroyShape( shapeId, true );
			if ( pick % 2 )
			{
				createSensorShape( target, pick / 3 );
			}
		}
		else if ( kind == 17 && bodyCount > 4 )
		{
			b3DestroyBody( target );
			bodies[pick % bodyCount] = bodies[bodyCount - 1];
			bodyCount -= 1;
		}
		else if ( kind == 18 )
		{
			b3RayResult r = b3World_CastRayClosest( worldId, pickPlace( pick / 3, 1.0f ), pickPlace( pick / 11, 2.0f ),
													b3DefaultQueryFilter() );
			out[n++] = (float)r.shapeId.index1;
			out[n++] = r.hit ? (float)b3Shape_IsSensor( r.shapeId ) : 0.0f;
		}
	}
	b3DestroyWorld( worldId );
	return n;
}

static float mixFriction( float frictionA, uint64_t idA, float frictionB, uint64_t idB )
{
	return 0.5f * ( frictionA + frictionB ) + 0.01f * (float)( ( idA + 2 * idB ) % 30 );
}

static float mixRestitution( float restitutionA, uint64_t idA, float restitutionB, uint64_t idB )
{
	(void)idA, (void)idB;
	return 0.5f * ( restitutionA + restitutionB );
}

static uint64_t digestContacts( uint64_t digest, const b3ContactData* contacts, int count )
{
	digest = digestInt( digest, count );
	for ( int i = 0; i < count; ++i )
	{
		digest = digestInt( digest, contacts[i].contactId.index1 );
		digest = digestInt( digest, contacts[i].shapeIdA.index1 );
		digest = digestInt( digest, contacts[i].shapeIdB.index1 );
		digest = digestInt( digest, contacts[i].manifoldCount );
	}
	return digest;
}

// Writes what the accessors of a body, of its shapes and of the world return.
static int putAccess( float* out, b3WorldId worldId, b3World* world, b3BodyId bodyId, b3Vec3 point )
{
	static b3ContactData contacts[512];
	uint64_t bodyHash = 14695981039346656037ull, shapeHash = bodyHash, worldHash = bodyHash;
	b3Vec3 vectors[] = {
		b3Body_GetLocalPoint( bodyId, point ),		   b3Body_GetWorldPoint( bodyId, point ),
		b3Body_GetLocalVector( bodyId, point ),		   b3Body_GetWorldVector( bodyId, point ),
		b3Body_GetLocalPointVelocity( bodyId, point ), b3Body_GetWorldPointVelocity( bodyId, point ),
		b3Body_GetLocalCenter( bodyId ),			   b3Body_GetMaxExtent( bodyId ),
		b3Body_GetMaxExtentOrigin( bodyId ),		   b3Body_GetLinearVelocity( bodyId ),
		b3Body_GetAngularVelocity( bodyId ),
	};
	b3Matrix3 matrices[] = { b3Body_GetLocalRotationalInertia( bodyId ), b3Body_GetWorldInverseRotationalInertia( bodyId ) };
	float numbers[] = {
		b3Body_GetMass( bodyId ),		   b3Body_GetInverseMass( bodyId ),	   b3Body_GetMinExtent( bodyId ),
		b3Body_GetLinearDamping( bodyId ), b3Body_GetAngularDamping( bodyId ), b3Body_GetGravityScale( bodyId ),
		b3Body_GetSleepThreshold( bodyId ), b3Body_GetSafetyFactor( bodyId ),
	};
	int flags[] = {
		b3Body_IsSleepEnabled( bodyId ),		 b3Body_IsFixedRotation( bodyId ),
		b3Body_IsFastRotationAllowed( bodyId ), b3Body_IsContactRecyclingEnabled( bodyId ),
		b3Body_IsEnabled( bodyId ),				 b3Body_GetShapeCount( bodyId ),
		b3Body_GetJointCount( bodyId ),			 (int)b3Body_GetType( bodyId ),
		(int)world->bodies.data[bodyId.index1 - 1].flags,
	};
	bodyHash = digestWords( bodyHash, vectors, sizeof( vectors ) );
	bodyHash = digestWords( bodyHash, matrices, sizeof( matrices ) );
	bodyHash = digestWords( bodyHash, numbers, sizeof( numbers ) );
	bodyHash = digestWords( bodyHash, flags, sizeof( flags ) );
	bodyHash = digestContacts( bodyHash, contacts, b3Body_GetContactData( bodyId, contacts, 512 ) );

	b3ShapeId shapeIds[64];
	int shapeCount = b3Body_GetShapes( bodyId, shapeIds, 64 );
	for ( int i = 0; i < shapeCount; ++i )
	{
		b3ShapeId id = shapeIds[i];
		b3MassData mass = b3Shape_ComputeMassData( id );
		b3SurfaceMaterial material = b3Shape_GetSurfaceMaterial( id );
		b3Filter filter = b3Shape_GetFilter( id );
		float values[] = { b3Shape_GetDensity( id ), b3Shape_GetFriction( id ), b3Shape_GetRestitution( id ),
						   material.rollingResistance, mass.mass };
		int events[] = { b3Shape_AreContactEventsEnabled( id ), b3Shape_ArePreSolveEventsEnabled( id ),
						 b3Shape_AreHitEventsEnabled( id ), (int)b3Shape_GetType( id ), filter.groupIndex,
						 (int)filter.categoryBits };
		shapeHash = digestWords( shapeHash, values, sizeof( values ) );
		b3AABB box = b3Shape_GetAABB( id );
		shapeHash = digestWords( shapeHash, &box, sizeof( box ) );
		shapeHash = digestWords( shapeHash, &mass.center, sizeof( b3Vec3 ) );
		shapeHash = digestWords( shapeHash, &mass.inertia, sizeof( b3Matrix3 ) );
		shapeHash = digestWords( shapeHash, events, sizeof( events ) );
		shapeHash = digestContacts( shapeHash, contacts, b3Shape_GetContactData( id, contacts, 512 ) );
		if ( b3Shape_GetType( id ) == b3_sphereShape )
		{
			b3Sphere sphere = b3Shape_GetSphere( id );
			shapeHash = digestWords( shapeHash, &sphere, sizeof( sphere ) );
		}
		else if ( b3Shape_GetType( id ) == b3_capsuleShape )
		{
			b3Capsule capsule = b3Shape_GetCapsule( id );
			shapeHash = digestWords( shapeHash, &capsule, sizeof( capsule ) );
		}
		else if ( b3Shape_GetType( id ) == b3_meshShape )
		{
			b3Mesh mesh = b3Shape_GetMesh( id );
			shapeHash = digestWords( shapeHash, &mesh.scale, sizeof( b3Vec3 ) );
			shapeHash = digestInt( shapeHash, mesh.data->triangleCount );
		}
		else if ( b3Shape_GetType( id ) == b3_heightShape )
		{
			const b3HeightFieldData* heightField = b3Shape_GetHeightField( id );
			shapeHash = digestInt( shapeHash, heightField->columnCount );
			shapeHash = digestInt( shapeHash, heightField->rowCount );
		}
		else if ( b3Shape_GetType( id ) == b3_compoundShape )
		{
			const b3CompoundData* c = b3Shape_GetCompound( id );
			shapeHash = digestInt( shapeHash, c->capsuleCount + c->hullCount + c->meshCount + c->sphereCount );
		}
		else
		{
			const b3HullData* hull = b3Shape_GetHull( id );
			shapeHash = digestWords( shapeHash, b3GetHullPoints( hull ), hull->vertexCount * (int)sizeof( b3Vec3 ) );
		}
	}

	b3AABB bounds = b3World_GetBounds( worldId );
	b3Counters s = b3World_GetCounters( worldId );
	b3Capacity capacity = b3World_GetMaxCapacity( worldId );
	int counts[] = { s.bodyCount, s.shapeCount, s.contactCount, s.jointCount, s.islandCount, s.awakeContactCount, s.recycledContactCount,
					 s.staticTreeHeight, s.treeHeight };
	int capacities[] = { capacity.staticShapeCount, capacity.dynamicShapeCount, capacity.staticBodyCount,
						 capacity.dynamicBodyCount, capacity.contactCount };
	float settings[] = { b3World_GetRestitutionThreshold( worldId ),
						 b3World_GetHitEventThreshold( worldId ),
						 b3World_GetContactRecycleDistance( worldId ),
						 b3World_GetMaximumLinearSpeed( worldId ),
						 b3World_GetIsotropicInertiaTolerance( worldId ),
						 (float)b3World_GetRestitutionIterations( worldId ),
						 (float)b3World_IsRestitutionPropagationEnabled( worldId ) };
	b3Vec3 gravity = b3World_GetGravity( worldId );
	worldHash = digestWords( worldHash, &bounds, sizeof( bounds ) );
	worldHash = digestWords( worldHash, counts, sizeof( counts ) );
	worldHash = digestWords( worldHash, s.colorCounts, sizeof( s.colorCounts ) );
	int narrow[] = { s.satCallCount, s.satCacheHitCount, s.distanceIterations, s.pushBackIterations, s.rootIterations };
	worldHash = digestWords( worldHash, narrow, sizeof( narrow ) );
	worldHash = digestWords( worldHash, s.manifoldCounts, sizeof( s.manifoldCounts ) );
	worldHash = digestWords( worldHash, capacities, sizeof( capacities ) );
	worldHash = digestWords( worldHash, settings, sizeof( settings ) );
	worldHash = digestWords( worldHash, &gravity, sizeof( gravity ) );
	int n = putBits( out, bodyHash );
	n += putBits( out + n, shapeHash );
	return n + putBits( out + n, worldHash );
}

static void changeGeometry( b3ShapeId shapeId, int pick )
{
	float size = pickNumber( pick, 3, 3, 0.6f, 0.3f );
	if ( pick % 3 == 0 )
	{
		b3Sphere sphere = { { 0.1f * size, 0.0f, 0.0f }, 0.5f * size };
		b3Shape_SetSphere( shapeId, &sphere );
	}
	else if ( pick % 3 == 1 )
	{
		b3Capsule capsule = { { -0.3f * size, 0.0f, 0.0f }, { 0.3f * size, 0.1f, 0.0f }, 0.3f * size };
		b3Shape_SetCapsule( shapeId, &capsule );
	}
	else
	{
		b3BoxHull box = b3MakeBoxHull( 0.5f * size, 0.4f * size, 0.6f * size );
		b3Shape_SetHull( shapeId, &box.base );
	}
}

static void changeBody( b3BodyId id, int change, int pick )
{
	bool flag = pick % 2 == 0;
	switch ( change )
	{
		case 0:
			b3Body_SetLinearDamping( id, pickNumber( pick, 1, 4, 0.0f, 0.5f ) );
			b3Body_SetAngularDamping( id, pickNumber( pick, 4, 4, 0.0f, 0.7f ) );
			break;
		case 1:
			b3Body_SetGravityScale( id, pickNumber( pick, 1, 5, -0.5f, 0.5f ) );
			break;
		case 2:
			b3Body_EnableSleep( id, flag );
			break;
		case 3:
			b3Body_SetSleepThreshold( id, pickNumber( pick, 1, 4, 0.0f, 0.4f ) );
			break;
		case 4:
			b3Body_SetSafetyFactor( id, pickNumber( pick, 1, 4, 0.0f, 0.3f ) );
			break;
		case 5:
			b3Body_SetFixedRotation( id, flag );
			break;
		case 6:
			b3Body_AllowFastRotation( id, flag );
			break;
		case 7:
			b3Body_EnableContactRecycling( id, flag );
			break;
		case 8:
			b3Body_EnableHitEvents( id, flag );
			break;
		default:
			b3Body_SetAwake( id, flag );
			break;
	}
}

static void changeShape( b3ShapeId id, int change, int pick )
{
	bool flag = pick % 2 == 0;
	switch ( change )
	{
		case 0:
			b3Shape_SetDensity( id, pickNumber( pick, 2, 4, 0.0f, 500.0f ), flag );
			break;
		case 1:
			b3Shape_SetFriction( id, pickNumber( pick, 1, 4, 0.0f, 0.4f ) );
			break;
		case 2:
			b3Shape_SetRestitution( id, pickNumber( pick, 1, 4, 0.0f, 0.3f ) );
			break;
		case 3:
		{
			b3SurfaceMaterial material = b3Shape_GetSurfaceMaterial( id );
			material.friction = pickNumber( pick, 1, 4, 0.0f, 0.4f );
			material.rollingResistance = pickNumber( pick, 4, 3, 0.0f, 0.1f );
			material.tangentVelocity = pickVelocity( pick / 12 );
			b3Shape_SetSurfaceMaterial( id, material );
		}
		break;
		case 4:
		case 5:
		{
			b3Filter filter = b3DefaultFilter();
			filter.categoryBits = 1ull << ( pick / 2 % 3 );
			filter.maskBits = pick / 6 % 3 ? B3_DEFAULT_MASK_BITS : 3;
			filter.groupIndex = pick / 18 % 5 - 2;
			b3Shape_SetFilter( id, filter, flag );
		}
		break;
		case 6:
			b3Shape_EnableContactEvents( id, flag );
			break;
		case 7:
			b3Shape_EnablePreSolveEvents( id, flag );
			break;
		case 8:
			b3Shape_EnableHitEvents( id, flag );
			break;
		default:
			b3Shape_EnableSensorEvents( id, flag );
			break;
	}
}

static void changeWorld( b3WorldId id, int change, int pick )
{
	bool flag = pick % 2 == 0;
	switch ( change )
	{
		case 0:
			b3World_SetGravity( id, b3MulSV( 5.0f, pickVelocity( pick ) ) );
			break;
		case 1:
			b3World_SetRestitutionThreshold( id, pickNumber( pick, 1, 4, -0.5f, 0.5f ) );
			break;
		case 2:
			b3World_SetRestitutionIterations( id, pick % 5 == 0 ? 100 : pick % 5 );
			break;
		case 3:
			b3World_EnableRestitutionPropagation( id, flag );
			break;
		case 4:
			b3World_SetHitEventThreshold( id, pickNumber( pick, 1, 4, -0.5f, 0.5f ) );
			break;
		case 5:
			b3World_SetContactTuning( id, pickNumber( pick, 1, 4, 0.0f, 20.0f ), pickNumber( pick, 4, 3, 1.0f, 5.0f ),
									  pickNumber( pick, 12, 3, -1.0f, 2.0f ) );
			break;
		case 6:
			b3World_SetContactRecycleDistance( id, pickNumber( pick, 1, 5, -0.02f, 0.02f ) );
			break;
		case 7:
			b3World_SetMaximumLinearSpeed( id, pickNumber( pick, 1, 3, 4.0f, 50.0f ) );
			break;
		case 8:
			b3World_SetIsotropicInertiaTolerance( id, pickNumber( pick, 1, 4, -0.5f, 0.6f ) );
			break;
		case 9:
			b3World_SetFrictionCallback( id, flag ? mixFriction : NULL );
			break;
		default:
			b3World_SetRestitutionCallback( id, flag ? mixRestitution : NULL );
			break;
	}
}

static void pushWithFluid( b3ShapeId id, int pick, bool wake )
{
	b3Vec3 flow = b3MulSV( 4.0f, pickVelocity( pick / 2 ) );
	if ( pick % 2 )
	{
		// A strong wind reaches the limit of the force.
		float strength = pick % 11 == 0 ? 900.0f : pick % 11 < 4 ? 40.0f : 4.0f;
		b3Vec3 wind = { pickNumber( pick, 2, 9, -1.0f, 0.25f ), pickNumber( pick, 18, 5, -0.5f, 0.25f ),
						pickNumber( pick, 90, 7, -0.75f, 0.25f ) };
		b3Shape_ApplyWind( id, b3MulSV( strength, wind ), pickNumber( pick, 5, 4, 0.0f, 0.7f ), pickNumber( pick, 7, 3, 0.0f, 0.6f ), wake );
		return;
	}
	b3Vec3 normal = pick % 3 ? (b3Vec3){ 0.0f, 1.0f, 0.0f } : b3Normalize( (b3Vec3){ 0.2f, 1.0f, -0.3f } );
	b3Vec3 position = { 0.0f, pickNumber( pick, 11, 5, -3.0f, 1.0f ), 0.0f };
	b3Shape_ApplyBuoyancy( id, normal, position, pickNumber( pick, 13, 3, 500.0f, 700.0f ), flow,
						   pickNumber( pick, 17, 4, 0.0f, 15.0f ), pickNumber( pick, 19, 4, 0.0f, 15.0f ), wake );
}

// Creates a mesh: a ready shape, or triangles on a coarse grid that overlap and
// share vertices.
static b3MeshData* createTraceMesh( const float* f, int count )
{
	int kind = (int)f[0], pick = (int)f[1];
	b3Vec3 size = { f[2], f[3], f[4] }, center = { f[5], f[6], f[7] };
	int xCount = 1 + pick % 7, zCount = 1 + pick / 7 % 5;
	switch ( kind )
	{
		case 0:
			return b3CreateGridMesh( xCount, zCount, size.x, 1 + pick / 35 % 4, pick / 140 % 2 );
		case 1:
			return b3CreateWaveMesh( xCount, zCount, size.x, size.y, 0.5f * size.z, 0.3f * size.y );
		case 2:
			return b3CreateTorusMesh( 2 + xCount, 2 + zCount, 1.0f + size.x, size.y );
		case 3:
			return b3CreateBoxMesh( center, size, pick % 2 );
		case 4:
			return b3CreateHollowBoxMesh( center, size );
		case 5:
			return b3CreatePlatformMesh( center, size.x, size.y, size.z );
		default:
			break;
	}

	b3Vec3 vertices[64];
	int indices[256];
	uint8_t materials[64];
	int vertexCount = 3 + pick % 22;
	int triangleCount = ( count - 8 - 3 * vertexCount ) / 4;
	const float* g = f + 8;
	for ( int i = 0; i < vertexCount; ++i, g += 3 )
	{
		vertices[i] = (b3Vec3){ g[0], g[1], g[2] };
	}
	for ( int i = 0; i < triangleCount; ++i, g += 4 )
	{
		indices[3 * i + 0] = (int)g[0] % vertexCount;
		indices[3 * i + 1] = (int)g[1] % vertexCount;
		indices[3 * i + 2] = (int)g[2] % vertexCount;
		materials[i] = (uint8_t)( (int)g[3] % 9 );
	}
	b3MeshDef def = { 0 };
	def.vertices = vertices;
	def.indices = indices;
	def.vertexCount = vertexCount;
	def.triangleCount = triangleCount;
	def.materialIndices = pick / 22 % 2 ? materials : NULL;
	def.weldVertices = pick / 44 % 3 != 0;
	def.weldTolerance = pick / 44 % 3 == 1 ? 0.01f : 0.5f;
	def.useMedianSplit = pick / 132 % 2;
	def.identifyEdges = pick / 264 % 4 != 0;
	def.clockWiseWinding = pick / 1056 % 2;
	return b3CreateMesh( &def, NULL, 0 );
}

// What the static bodies of surfaceSteps have.
enum
{
	plainGround,
	meshGround,
	terrainGround,
	compoundGround,
};

static b3MeshData* pickMesh( int pick, b3Vec3* scale )
{
	float f[8] = { (float)( pick % 6 ), (float)( pick / 6 ), 1.0f + 0.2f * ( pick / 3 % 3 ), 0.4f, 0.6f };
	*scale = (b3Vec3){ pick / 5 % 4 ? 1.0f : -1.0f, 0.5f + 0.5f * ( pick / 7 % 3 ), pick / 11 % 3 ? 1.0f : 1.5f };
	// The meshes leak, because their shapes use them. The tool ends at once.
	return createTraceMesh( f, 8 );
}

// Returns one of the ready or bumpy height fields. The first triangle has no hole.
static b3HeightFieldData* pickHeightField( int pick, int least )
{
	int countX = least + pick / 8 % 12, countZ = least + pick / 96 % 12;
	b3Vec3 scale = { 0.6f + 0.3f * ( pick / 5 % 4 ), 0.5f + 0.5f * ( pick / 7 % 3 ), 0.6f + 0.3f * ( pick / 11 % 4 ) };
	// The height fields leak, because their shapes use them. The tool ends at once.
	if ( pick % 4 == 0 )
	{
		return b3CreateGrid( countZ, countX, scale, pick / 4 % 2 );
	}
	if ( pick % 4 == 1 )
	{
		return b3CreateWave( countZ, countX, scale, 0.05f * ( pick / 13 % 5 ), 0.04f * ( pick / 17 % 6 ), pick / 4 % 2 );
	}
	float heights[1024];
	uint8_t materials[1024];
	for ( int i = 0; i < countX * countZ; ++i )
	{
		heights[i] = 0.1f * ( ( 7 * ( i / countX ) + 5 * ( i % countX ) * ( i % countX ) + pick ) % ( 1 + pick / 19 % 7 ) );
	}
	for ( int i = 0; i < ( countX - 1 ) * ( countZ - 1 ); ++i )
	{
		materials[i] = i % 9 == 5 ? B3_HEIGHT_FIELD_HOLE : (uint8_t)( ( i + pick ) % 6 );
	}
	b3HeightFieldDef def = { heights, materials, scale, countX, countZ, 0.05f, 0.5f, pick % 4 == 3 && pick / 4 % 3 == 0 };
	return b3CreateHeightField( &def );
}

static void pickMaterials( b3SurfaceMaterial* materials, int count, int pick )
{
	for ( int i = 0; i < count; ++i )
	{
		materials[i] = b3DefaultSurfaceMaterial();
		materials[i].friction = 0.3f * ( ( pick + i ) % 4 );
		materials[i].restitution = ( pick + i ) % 3 == 0 ? 0.5f : 0.0f;
		materials[i].rollingResistance = ( pick + i ) % 5 == 0 ? 0.1f : 0.0f;
		materials[i].tangentVelocity = ( pick + i ) % 6 == 0 ? (b3Vec3){ 2.0f, 0.0f, 1.0f } : b3Vec3_zero;
		materials[i].userMaterialId = (uint64_t)( 10 + ( pick + i ) % 80 );
	}
}

// Returns a group of spheres, capsules, boxes and meshes.
static b3CompoundData* pickCompound( int pick, int count, float spacing )
{
	static b3CompoundCapsuleDef capsules[64];
	static b3CompoundHullDef hulls[64];
	static b3CompoundMeshDef meshes[64];
	static b3CompoundSphereDef spheres[64];
	static b3SurfaceMaterial materials[64][16];
	static b3BoxHull boxes[64];
	b3CompoundDef def = { capsules, 0, hulls, 0, meshes, 0, spheres, 0 };
	for ( int i = 0; i < count; ++i )
	{
		int part = ( pick + 7919 * i ) % 1000000;
		b3Vec3 place = pickPlace( part / 8, spacing );
		b3Transform transform = { place, pickRotation( part / 11 ) };
		float size = pickNumber( part, 3, 4, 0.3f, 0.3f );
		pickMaterials( materials[i], 16, part );
		if ( part % 8 < 3 )
		{
			// The reference turns the velocity of a belt around here, see D-025.
			materials[i][0].tangentVelocity = b3Vec3_zero;
		}
		if ( part % 8 == 0 )
		{
			spheres[def.sphereCount++] = (b3CompoundSphereDef){ { place, size }, materials[i][0] };
		}
		else if ( part % 8 < 3 )
		{
			b3Vec3 end = b3Add( place, b3RotateVector( transform.q, (b3Vec3){ 2.0f * size, 0.0f, 0.0f } ) );
			capsules[def.capsuleCount++] = (b3CompoundCapsuleDef){ { place, end, size }, materials[i][0] };
		}
		else if ( part % 8 < 6 )
		{
			boxes[i] = b3MakeBoxHull( size, 0.4f, 1.5f * size );
			hulls[def.hullCount++] = (b3CompoundHullDef){ &boxes[i].base, transform, materials[i][0] };
		}
		else
		{
			b3Vec3 scale;
			b3MeshData* mesh = pickMesh( part / 16, &scale );
			meshes[def.meshCount++] = (b3CompoundMeshDef){ mesh, transform, scale, materials[i], mesh->materialCount };
		}
	}
	return b3CreateCompound( &def );
}

static void createWorldMesh( b3BodyId bodyId, int pick, int ground )
{
	b3ShapeDef def = b3DefaultShapeDef();
	b3SurfaceMaterial materials[4];
	pickMaterials( materials, 4, pick );
	def.materials = pick % 3 ? materials : NULL;
	def.materialCount = pick % 3 ? 1 + pick / 3 % 4 : 0;
	def.baseMaterial = materials[1];
	def.isSensor = pick % 7 == 0;
	def.enableSensorEvents = pick % 2 == 0;
	def.enableContactEvents = pick % 5 != 0;
	def.enableHitEvents = pick % 4 == 0;
	def.enablePreSolveEvents = pick % 7 == 0;
	if ( ground == compoundGround && pick % 11 )
	{
		def.isSensor = false;
		b3CreateBakedCompoundShape( bodyId, &def, pickCompound( pick / 16, 1 + pick % 24, 0.6f ) );
		return;
	}
	if ( ground == terrainGround && pick % 11 )
	{
		b3CreateHeightFieldShape( bodyId, &def, pickHeightField( pick / 16, 2 ) );
		return;
	}
	b3Vec3 scale;
	b3MeshData* mesh = pickMesh( pick / 16, &scale );
	b3CreateMeshShape( bodyId, &def, mesh, scale );
}

// Asks the world, a body and its shapes every query that a mesh answers.
static int askMeshes( float* out, b3WorldId worldId, b3BodyId target, int pick )
{
	QueryLog log = { .digest = 14695981039346656037ull, .mode = pick % 5 };
	b3QueryFilter filter = b3DefaultQueryFilter();
	b3Vec3 origin = pickPlace( pick / 5, 0.9f ), translation = pickPlace( pick / 1225, 2.3f );
	b3BoxHull box = b3MakeBoxHull( 0.5f, 0.3f, 0.4f );
	b3ShapeProxy proxy = { box.boxPoints, pick % 3 ? 8 : 1, pick % 2 ? 0.2f : 0.0f };
	b3Capsule mover = { { 0.0f, -0.4f, 0.0f }, { 0.1f, 0.4f, 0.0f }, 0.3f };
	b3Transform pose = b3Body_GetTransform( target );

	b3AABB box2 = { b3Min( origin, b3Add( origin, translation ) ), b3Max( origin, b3Add( origin, translation ) ) };
	b3World_OverlapAABB( worldId, box2, filter, logOverlap, &log );
	b3World_OverlapShape( worldId, origin, &proxy, filter, logOverlap, &log );
	b3World_CastRay( worldId, origin, translation, filter, logCast, &log );
	b3RayResult r = b3World_CastRayClosest( worldId, origin, translation, filter );
	logHit( &log, r.shapeId, r.point, r.normal, r.fraction, r.userMaterialId, r.triangleIndex, r.childIndex );
	b3World_CastShape( worldId, origin, &proxy, translation, filter, logCast, &log );
	// The reference can only stop between two shapes, not between two planes.
	log.mode = 0;
	b3World_CollideMover( worldId, origin, &mover, filter, logPlanes, &log );
	int n = 0;
	out[n++] = b3World_CastMover( worldId, origin, &mover, translation, filter, NULL, &log );

	b3Vec3 towards = b3MulAdd( b3Sub( pose.p, origin ), 0.2f, translation );
	n += putBodyCast( out + n, b3Body_CastRay( target, origin, towards, filter, 1.0f, pose ) );
	n += putBodyCast( out + n, b3Body_CastShape( target, origin, &proxy, towards, filter, 1.0f, pick % 2 == 0, pose ) );
	out[n++] = (float)b3Body_OverlapShape( target, origin, &proxy, filter, pose );
	b3ShapeId shapeIds[64];
	int shapeCount = b3Body_GetShapes( target, shapeIds, 64 );
	for ( int i = 0; i < shapeCount; ++i )
	{
		b3WorldCastOutput output = b3Shape_RayCast( shapeIds[i], origin, towards );
		log.digest = digestWords( log.digest, &output.point, sizeof( b3Vec3 ) );
		log.digest = digestWords( log.digest, &output.normal, sizeof( b3Vec3 ) );
		log.digest = digestWords( log.digest, &output.fraction, sizeof( float ) );
	}
	return n + putLog( out + n, &log );
}

static bool staysStatic( b3BodyId bodyId )
{
	b3ShapeId shapeIds[64];
	int shapeCount = b3Body_GetShapes( bodyId, shapeIds, 64 );
	for ( int i = 0; i < shapeCount; ++i )
	{
		b3ShapeType type = b3Shape_GetType( shapeIds[i] );
		if ( type == b3_heightShape || type == b3_compoundShape )
		{
			return true;
		}
	}
	return false;
}

// The reference turns the velocity of some belts around, see D-025.
static void stopBelts( b3BodyId bodyId, bool compounds )
{
	b3ShapeId shapeIds[64];
	int shapeCount = compounds ? b3Body_GetShapes( bodyId, shapeIds, 64 ) : 0;
	for ( int i = 0; i < shapeCount; ++i )
	{
		b3SurfaceMaterial material = b3Shape_GetSurfaceMaterial( shapeIds[i] );
		if ( b3Shape_GetType( shapeIds[i] ) != b3_compoundShape )
		{
			material.tangentVelocity = b3Vec3_zero;
			b3Shape_SetSurfaceMaterial( shapeIds[i], material );
		}
	}
}

// The reference gives a wrong point for some compounds, see D-025.
static bool pickHitPair( b3ShapeId shapeIdA, b3ShapeId shapeIdB, b3Pos point, b3Vec3 normal, void* context )
{
	(void)point, (void)normal, (void)context;
	return ( shapeIdA.index1 + shapeIdB.index1 ) % 5 != 0;
}

// Changes every setting of the world, the bodies and the shapes between the
// steps, with joints and sensors.
static int surfaceSteps( float* out, const float* f, int count, int ground )
{
	bool meshes = ground != plainGround, terrain = ground == terrainGround, compounds = ground == compoundGround;
	int settings = (int)f[0];
	b3WorldDef worldDef = makeTraceWorldDef();
	b3WorldId worldId = b3CreateWorld( &worldDef );
	b3World* world = b3GetWorldFromId( worldId );
	b3World_SetPreSolveCallback( worldId, compounds ? pickHitPair : pickHit, NULL );
	b3World_SetCustomFilterCallback( worldId, pickPair, NULL );
	b3BodyId bodies[64];
	int bodyCount = 0, n = 0;
	for ( int i = 1; i + 2 < count; i += 3 )
	{
		int kind = (int)f[i], pick = (int)f[i + 1], part = (int)f[i + 2];
		if ( kind == 0 )
		{
			b3BodyDef def = b3DefaultBodyDef();
			def.type = bodyCount == 0 || pick % 7 == 0 ? b3_staticBody : pick % 7 == 1 ? b3_kinematicBody : b3_dynamicBody;
			def.isEnabled = part % 13 != 0;
			def.isAwake = part % 5 != 0;
			def.isBullet = part % 6 == 0;
			def.position = bodyCount == 0 ? (b3Vec3){ 0.0f, -4.0f, 0.0f } : pickPlace( pick / 7, 0.7f );
			def.rotation = bodyCount == 0 ? b3Quat_identity : pickRotation( part / 7 );
			if ( terrain && bodyCount == 0 )
			{
				// A height field starts at the origin of its body.
				def.position = (b3Vec3){ -5.0f, -4.0f, -5.0f };
			}
			def.linearVelocity = b3MulSV( meshes && part % 3 == 0 ? 90.0f : 5.0f, pickVelocity( part / 11 ) );
			bodies[bodyCount] = b3CreateBody( worldId, &def );
			if ( terrain && bodyCount == 0 )
			{
				b3ShapeDef shapeDef = b3DefaultShapeDef();
				b3CreateHeightFieldShape( bodies[0], &shapeDef, pickHeightField( settings, 8 ) );
			}
			else if ( compounds && bodyCount == 0 )
			{
				b3ShapeDef shapeDef = b3DefaultShapeDef();
				b3CreateBakedCompoundShape( bodies[0], &shapeDef, pickCompound( settings, 60, 1.2f ) );
			}
			else if ( meshes && def.type != b3_dynamicBody )
			{
				// Many meshes in one place need more colors than there are.
				int meshCount = bodyCount == 0 && settings % 5 == 0 ? 30 : 1;
				for ( int j = 0; j < meshCount; ++j )
				{
					createWorldMesh( bodies[bodyCount], ( bodyCount ? part / 4 : settings ) + 96 * j,
									 def.type == b3_staticBody ? ground : meshGround );
				}
			}
			else if ( bodyCount == 0 )
			{
				b3ShapeDef shapeDef = b3DefaultShapeDef();
				b3BoxHull box = b3MakeBoxHull( 8.0f, 1.0f, 8.0f );
				b3CreateHullShape( bodies[0], &shapeDef, &box.base );
			}
			else if ( part % 4 == 0 )
			{
				createSensorShape( bodies[bodyCount], part / 4 );
			}
			else
			{
				createSolverShape( bodies[bodyCount], part / 4, 0.7f, true );
				stopBelts( bodies[bodyCount], compounds );
			}
			bodyCount += 1;
			continue;
		}
		b3BodyId target = bodies[pick % bodyCount];
		b3ShapeId shapeIds[64];
		int shapeCount = b3Body_GetShapes( target, shapeIds, 64 );
		b3ShapeId shapeId = shapeCount ? shapeIds[pick / 64 % shapeCount] : b3_nullShapeId;
		bool isCompound = shapeCount > 0 && b3Shape_GetType( shapeId ) == b3_compoundShape;
		if ( kind < 8 )
		{
			float timeStep = pick % 20 == 0 ? 0.0f : 1.0f / 60.0f;
			for ( int j = 0; j <= part % ( settings % 2 ? 4 : 20 ); ++j )
			{
				for ( int k = 0; k < bodyCount && settings % 3; ++k )
				{
					int fluidCount = b3Body_GetShapes( bodies[k], shapeIds, 64 );
					for ( int l = 0; l < fluidCount; ++l )
					{
						pushWithFluid( shapeIds[l], settings / 3 + k, settings % 5 == 0 );
					}
				}
				// The reference keeps the old count in a step without a contact.
				world->taskContexts.data[0].recycledContactCount = 0;
				b3World_Step( worldId, timeStep, 4 );
				if ( isTornApart( world ) )
				{
					b3DestroyWorld( worldId );
					return n;
				}
			}
			n += putImpulses( out + n, world );
			n += putIslands( out + n, world );
			n += putJoints( out + n, world );
			n += putSensors( out + n, worldId, world );
		}
		else if ( kind < 10 )
		{
			b3BodyId other = bodies[part % bodyCount];
			if ( !B3_ID_EQUALS( target, other ) )
			{
				createTraceJoint( worldId, target, other, pick / 7, part / 3 );
			}
		}
		else if ( kind < 12 )
		{
			// The reference refuses to move these, and then stays locked.
			b3Body_SetType( target, staysStatic( target ) ? b3_staticBody : (b3BodyType)( part % 3 ) );
		}
		else if ( kind < 14 )
		{
			if ( b3Body_IsEnabled( target ) )
			{
				b3Body_Disable( target );
			}
			else
			{
				b3Body_Enable( target );
			}
		}
		else if ( kind < 16 )
		{
			changeBody( target, part % 10, part / 10 );
		}
		else if ( kind < 18 )
		{
			changeWorld( worldId, part % 11, part / 11 );
		}
		else if ( kind == 18 )
		{
			b3Vec3 impulse = b3MulSV( pickNumber( part, 9, 3, 20.0f, 900.0f ), pickVelocity( part / 27 ) );
			if ( part % 3 == 0 )
			{
				b3Body_ApplyLinearImpulse( target, impulse, pickPlace( part / 5, 0.7f ), part % 2 );
			}
			else if ( part % 3 == 1 )
			{
				b3Body_ApplyLinearImpulseToCenter( target, impulse, part % 2 );
			}
			else
			{
				b3Body_ApplyAngularImpulse( target, b3MulSV( 0.1f, impulse ), part % 2 );
			}
		}
		else if ( kind == 19 )
		{
			b3WorldTransform transform = b3Body_GetTransform( target );
			if ( part % 4 )
			{
				transform.p = b3Add( transform.p, b3MulSV( part % 4 == 1 ? 0.0001f : 0.1f, pickVelocity( part / 4 ) ) );
				transform.q = part % 5 ? transform.q : pickRotation( part / 5 );
				transform.q = part % 7 ? transform.q : b3NegateQuat( transform.q );
			}
			if ( part % 3 == 0 )
			{
				b3Body_SetFixedRotation( target, true );
			}
			b3Body_SetTargetTransform( target, transform, part % 11 == 0 ? 0.0f : 1.0f / 60.0f, part % 2 );
		}
		else if ( kind > 25 )
		{
			n += askMeshes( out + n, worldId, target, part );
		}
		else if ( kind == 20 && shapeCount < 16 && meshes && b3Body_GetType( target ) != b3_dynamicBody )
		{
			createWorldMesh( target, part, b3Body_GetType( target ) == b3_staticBody ? ground : meshGround );
		}
		else if ( kind == 20 && shapeCount < 16 )
		{
			createSolverShape( target, part, 0.8f, true );
			stopBelts( target, compounds );
		}
		else if ( shapeCount > 0 && kind < 23 && !isCompound && meshes && part % 4 && b3Body_GetType( target ) != b3_dynamicBody )
		{
			b3Vec3 scale;
			b3MeshData* mesh = pickMesh( part / 4, &scale );
			b3Shape_SetMesh( shapeId, mesh, scale );
		}
		else if ( shapeCount > 0 && kind < 23 && !isCompound )
		{
			changeGeometry( shapeId, part );
			if ( part % 2 )
			{
				b3Body_ApplyMassFromShapes( target );
			}
		}
		else if ( shapeCount > 0 )
		{
			int materialCount = isCompound ? 0 : b3Shape_GetMeshMaterialCount( shapeId );
			if ( meshes && part / 10 % 2 && materialCount > 0 )
			{
				b3SurfaceMaterial material = b3Shape_GetMeshSurfaceMaterial( shapeId, part / 20 % materialCount );
				material.friction = pickNumber( part, 100, 4, 0.0f, 0.4f );
				material.restitution = pickNumber( part, 400, 3, 0.0f, 0.4f );
				b3Shape_SetMeshMaterial( shapeId, material, part / 20 % materialCount );
			}
			int change = part % 10;
			changeShape( shapeId, isCompound && change < 4 ? 0 : change, part / 10 );
			stopBelts( target, compounds );
		}
		n += putAccess( out + n, worldId, world, target, pickPlace( part, 0.3f ) );
		n += draws ? putDrawing( out + n, worldId, world, part ) : 0;
	}
	b3DestroyWorld( worldId );
	return n;
}

static int putSubmerged( float* out, b3SubmergedVolume submerged )
{
	out[0] = submerged.volume;
	out[1] = submerged.center.x;
	out[2] = submerged.center.y;
	out[3] = submerged.center.z;
	return 4;
}

// Picks a water surface near a shape. Some surfaces are exactly along or across
// the axis of the capsule.
static b3Plane pickSurface( const float* f, b3Vec3 axis, float reach )
{
	int kind = (int)f[0];
	b3Vec3 normal = { f[1], f[2], f[3] };
	normal = kind == 0 ? axis : kind == 1 ? b3Cross( normal, axis ) : normal;
	normal = b3LengthSquared( normal ) > 1.0e-6f ? b3Normalize( normal ) : (b3Vec3){ 0.0f, 1.0f, 0.0f };
	return (b3Plane){ normal, reach * f[4] };
}

static int fillTraceMesh( float* in )
{
	in[0] = (float)( ( randomBits() >> 8 ) % 12 );
	in[1] = (float)( ( randomBits() >> 8 ) % 1000000 );
	for ( int i = 2; i < 5; ++i )
	{
		in[i] = 0.1f + 0.1f * (float)( ( randomBits() >> 8 ) % 15 );
	}
	for ( int i = 5; i < 8; ++i )
	{
		in[i] = randomRange( -2.0f, 2.0f );
	}
	if ( in[0] < 6.0f )
	{
		return 8;
	}
	if ( randomBits() >> 30 == 0 )
	{
		// Three vertices give triangles with the same center, which have no split.
		in[1] -= (float)( (int)in[1] % 22 );
	}
	int vertexCount = 3 + (int)in[1] % 22;
	int triangleCount = 1 + (int)( randomBits() >> 8 ) % 40;
	int n = 8;
	for ( int i = 0; i < vertexCount; ++i )
	{
		// Some vertices are almost the previous one: the mesh can weld them, or
		// get triangles with almost no area.
		bool repeat = i > 0 && randomBits() >> 30 == 0;
		float step = randomBits() >> 31 ? 0.004f : 0.0002f;
		for ( int k = 0; k < 3; ++k, ++n )
		{
			float jitter = randomBits() >> 31 ? 0.0f : step * (float)( randomBits() >> 30 );
			float place = 0.5f * (float)( (int)( ( randomBits() >> 8 ) % 9 ) - 4 );
			in[n] = ( repeat ? in[n - 3] : place ) + jitter;
		}
	}
	for ( int i = 0; i < 4 * triangleCount; ++i )
	{
		in[n++] = (float)( ( randomBits() >> 8 ) % 1000 );
	}
	return n;
}

// Writes the numbers of a mesh, and a digest of its arrays.
static int putMesh( float* out, const b3MeshData* m )
{
	if ( m == NULL )
	{
		return 1;
	}
	int n = put6( out, m->bounds );
	out[n++] = m->surfaceArea;
	out[n++] = (float)b3GetHeight( m );
	out[n++] = (float)m->materialCount;
	out[n++] = (float)m->degenerateCount;
	out[n++] = (float)m->nodeCount;
	out[n++] = (float)m->vertexCount;
	out[n++] = (float)m->triangleCount;

	uint64_t digest = 14695981039346656037ull;
	digest = digestWords( digest, b3GetMeshNodes( m ), m->nodeCount * (int)sizeof( b3MeshNode ) );
	digest = digestWords( digest, b3GetMeshVertices( m ), m->vertexCount * (int)sizeof( b3Vec3 ) );
	digest = digestWords( digest, b3GetMeshTriangles( m ), m->triangleCount * (int)sizeof( b3MeshTriangle ) );
	digest = digestWords( digest, b3GetMeshMaterialIndices( m ), m->triangleCount );
	n += putBits( out + n, digest );

	digest = 14695981039346656037ull;
	if ( m->edgeAngleOffset != 0 )
	{
		digest = digestWords( digest, b3GetMeshEdgeAngles( m ), 3 * m->triangleCount );
		digest = digestWords( digest, b3GetMeshVertexFlags( m ), m->vertexCount );
		const int* starts = (const int*)( (intptr_t)m + m->vertexRingOffset );
		for ( int i = 0; i <= m->vertexCount; ++i )
		{
			digest = digestInt( digest, ( starts[i] - starts[0] ) / 2 );
		}
		digest = digestWords( digest, (const uint8_t*)m + starts[0], starts[m->vertexCount] - starts[0] );
	}
	return n + putBits( out + n, digest );
}

typedef struct QueryTrace
{
	uint64_t digest;
	int count;
	int limit;
} QueryTrace;

static bool onMeshTriangle( b3Vec3 a, b3Vec3 b, b3Vec3 c, int triangleIndex, void* context )
{
	QueryTrace* trace = context;
	b3Vec3 triangle[] = { a, b, c };
	trace->digest = digestInt( trace->digest, triangleIndex );
	trace->digest = digestWords( trace->digest, triangle, sizeof( triangle ) );
	trace->count += 1;
	return trace->count != trace->limit;
}

static int putMeshCast( float* out, b3CastOutput o )
{
	out[0] = o.hit;
	out[1] = o.fraction;
	out[2] = (float)o.triangleIndex;
	out[3] = (float)o.materialIndex;
	int n = 4;
	n += put3( out + n, o.point );
	return n + put3( out + n, o.normal );
}

// Asks one mesh every query. The inputs before the mesh are the scale, the
// shape, the pose and the movement.
static int queryTraceMesh( float* out, const float* f, int count )
{
	b3MeshData* data = createTraceMesh( f + 24, count - 24 );
	if ( data == NULL )
	{
		return 1;
	}
	b3Mesh mesh = { data, { f[0], f[1], f[2] } };
	int pick = (int)f[3];
	b3Vec3 p1 = { f[4], f[5], f[6] }, extent = { f[7], f[8], f[9] }, translation = { f[10], f[11], f[12] };
	b3Transform transform = { { f[13], f[14], f[15] }, { { f[16], f[17], f[18] }, f[19] } };
	float radius = f[20], maxFraction = f[21];
	b3Vec3 points[4] = { p1, b3Add( p1, extent ), { p1.x + extent.x, p1.y, p1.z - extent.z }, { p1.x, p1.y - extent.y, p1.z } };

	int n = put6( out, b3ComputeMeshAABB( data, transform, mesh.scale ) );
	b3RayCastInput ray = { p1, translation, maxFraction };
	n += putMeshCast( out + n, b3RayCastMesh( &mesh, &ray ) );

	b3ShapeProxy proxy = { points, 1 + pick % 4, radius };
	b3ShapeCastInput cast = { proxy, translation, maxFraction, pick / 4 % 2 };
	n += putMeshCast( out + n, b3ShapeCastMesh( &mesh, &cast ) );
	out[n++] = b3OverlapMesh( &mesh, transform, &proxy );
	out[n++] = b3OverlapMesh( &mesh, b3Transform_identity, &proxy );

	b3Capsule mover = { p1, points[1], radius };
	b3PlaneResult planes[256];
	int planeCount = b3CollideMoverAndMesh( planes, 256, &mesh, &mover );
	uint64_t digest = 14695981039346656037ull;
	for ( int i = 0; i < planeCount; ++i )
	{
		digest = digestWords( digest, &planes[i].plane, sizeof( b3Plane ) );
		digest = digestWords( digest, &planes[i].point, sizeof( b3Vec3 ) );
		digest = digestInt( digest, planes[i].triangleIndex );
		digest = digestInt( digest, planes[i].materialIndex );
	}
	out[n++] = (float)planeCount;
	n += putBits( out + n, digest );

	QueryTrace trace = { 14695981039346656037ull, 0, pick / 8 % 2 ? 1000 : 2 };
	b3AABB box = { b3Min( p1, points[1] ), b3Max( p1, points[1] ) };
	b3QueryMesh( &mesh, box, onMeshTriangle, &trace );
	out[n++] = (float)trace.count;
	n += putBits( out + n, trace.digest );

	// The normals around a triangle, for the contacts.
	int triangleIndex = pick / 16 % data->triangleCount;
	b3MeshTriangle t = b3GetMeshTriangles( data )[triangleIndex];
	const b3Vec3* v = b3GetMeshVertices( data );
	b3Vec3 faceNormal = b3MakeNormalFromPoints( b3Mul( mesh.scale, v[t.index1] ), b3Mul( mesh.scale, v[t.index2] ),
												b3Mul( mesh.scale, v[t.index3] ) );
	faceNormal = mesh.scale.x * mesh.scale.y * mesh.scale.z < 0.0f ? b3Neg( faceNormal ) : faceNormal;
	b3Vec3 tilted = b3Normalize( b3Add( faceNormal, b3MulSV( 0.3f, b3Normalize( translation ) ) ) );
	for ( int k = 0; k < 3; ++k )
	{
		b3Vec3 normal = b3Vec3_zero;
		out[n++] = b3GetMeshNeighborNormal( &mesh, triangleIndex, k, &normal );
		n += put3( out + n, normal );
		out[n++] = ( b3GetMeshVertexFlag( &mesh, triangleIndex, k ) & ( b3_flatVertex | b3_concaveVertex ) ) == 0;
		out[n++] = b3IsInMeshVertexRing( &mesh, triangleIndex, k, faceNormal, 0.01f );
		out[n++] = b3IsInMeshVertexRing( &mesh, triangleIndex, k, tilted, 0.01f );
		out[n++] = b3IsInMeshVertexRing( &mesh, triangleIndex, k, tilted, 0.2f );
		out[n++] = b3IsInMeshVertexRing( &mesh, triangleIndex, k, b3Neg( faceNormal ), 0.2f );
	}
	b3DestroyMesh( data );
	return n;
}

// Collides one mesh with a sphere or a hull. The inputs are the scale, the
// options, the capacity, the other shape, its pose and the mesh.
// Creates a height field. The inputs are the scale, the limits, the numbers of
// points, the options, the heights and the materials.
static int putCompoundCast( float* out, const b3CompoundData* c, b3CastOutput o )
{
	int n = putMeshCast( out, o );
	// The port does not share equal materials, so the index is not the same.
	out[3] = (float)b3GetCompoundMaterials( c )[o.materialIndex].userMaterialId * o.hit;
	out[n++] = (float)o.childIndex;
	return n;
}

static bool onChild( const b3CompoundData* compound, int childIndex, void* context )
{
	(void)compound;
	uint64_t* digest = context;
	*digest = digestInt( *digest, childIndex );
	return true;
}

// Asks one compound every query.
static int queryTraceCompound( float* out, const float* f )
{
	int pick = (int)f[0];
	const b3CompoundData* c = pickCompound( pick, 1 + pick % 40, 0.8f );
	b3Vec3 p1 = { f[1], f[2], f[3] }, p2 = { f[4], f[5], f[6] };
	b3Transform transform = { { f[7], f[8], f[9] }, { { f[10], f[11], f[12] }, f[13] } };
	b3Vec3 points[4] = { p1, b3Lerp( p1, p2, 0.1f ), { p1.x + 0.3f, p1.y, p1.z - 0.4f }, { p1.x, p1.y - 0.5f, p1.z } };
	b3Vec3 translation = b3Sub( p2, p1 );
	float maxFraction = pick % 7 == 0 ? 0.4f : 1.0f;

	int n = put6( out, c->bounds );
	n += put6( out + n, b3ComputeCompoundAABB( c, transform ) );
	b3RayCastInput ray = { p1, translation, maxFraction };
	n += putCompoundCast( out + n, c, b3RayCastCompound( c, &ray ) );
	b3ShapeProxy proxy = { points, 1 + pick % 4, f[14] };
	b3ShapeCastInput cast = { proxy, translation, maxFraction, pick / 4 % 2 };
	n += putCompoundCast( out + n, c, b3ShapeCastCompound( c, &cast ) );
	out[n++] = b3OverlapCompound( c, transform, &proxy );
	out[n++] = b3OverlapCompound( c, b3Transform_identity, &proxy );

	b3Capsule mover = { p1, points[1], f[14] };
	b3PlaneResult planes[256];
	int planeCount = b3CollideMoverAndCompound( planes, 256, c, &mover );
	uint64_t digest = 14695981039346656037ull;
	for ( int i = 0; i < planeCount; ++i )
	{
		digest = digestWords( digest, &planes[i].plane, sizeof( b3Plane ) );
		digest = digestWords( digest, &planes[i].point, sizeof( b3Vec3 ) );
		digest = digestInt( digest, planes[i].triangleIndex );
		digest = digestInt( digest, planes[i].childIndex );
		digest = digestInt( digest, (int)b3GetCompoundMaterials( c )[planes[i].materialIndex].userMaterialId );
	}
	out[n++] = (float)planeCount;
	n += putBits( out + n, digest );

	digest = 14695981039346656037ull;
	b3AABB box = { b3Min( p1, p2 ), b3Max( p1, p2 ) };
	b3QueryCompound( c, box, onChild, &digest );
	return n + putBits( out + n, digest );
}

static b3HeightFieldData* createTraceHeightField( const float* f )
{
	int countX = (int)f[5], countZ = (int)f[6], options = (int)f[7];
	b3Vec3 scale = { f[0], f[1], f[2] };
	if ( options % 8 == 0 )
	{
		return b3CreateGrid( countZ, countX, scale, options / 8 % 2 );
	}
	if ( options % 8 == 1 )
	{
		return b3CreateWave( countZ, countX, scale, f[8], f[9], options / 8 % 2 );
	}
	float heights[100];
	uint8_t materials[100];
	int heightCount = countX * countZ;
	float lower = f[8], upper = f[8];
	for ( int i = 0; i < heightCount; ++i )
	{
		heights[i] = f[8 + i];
		lower = b3MinFloat( lower, heights[i] );
		upper = b3MaxFloat( upper, heights[i] );
	}
	for ( int i = 0; i < ( countX - 1 ) * ( countZ - 1 ); ++i )
	{
		materials[i] = options / 8 % 2 ? (uint8_t)f[8 + heightCount + i] : 0;
	}
	// The port finds the limits when there are none.
	bool hasLimits = f[3] != 0.0f || f[4] != 0.0f;
	b3HeightFieldDef def = { heights, materials, scale, countX, countZ, hasLimits ? f[3] : lower, hasLimits ? f[4] : upper,
							 options / 16 % 2 };
	return b3CreateHeightField( &def );
}

// Asks one height field every query.
static int queryTraceHeightField( float* out, const float* f )
{
	b3HeightFieldData* h = createTraceHeightField( f + 19 );
	int pick = (int)f[0];
	b3Vec3 p1 = { f[1], f[2], f[3] }, extent = { f[4], f[5], f[6] }, translation = { f[7], f[8], f[9] };
	b3Transform transform = { { f[10], f[11], f[12] }, { { f[13], f[14], f[15] }, f[16] } };
	float radius = f[17], maxFraction = f[18];
	b3Vec3 points[4] = { p1, b3Add( p1, extent ), { p1.x + extent.x, p1.y, p1.z - extent.z }, { p1.x, p1.y - extent.y, p1.z } };

	int n = put6( out, h->aabb );
	n += put6( out + n, b3ComputeHeightFieldAABB( h, transform ) );
	b3RayCastInput ray = { p1, translation, maxFraction };
	n += putMeshCast( out + n, b3RayCastHeightField( h, &ray ) );
	b3ShapeProxy proxy = { points, 1 + pick % 4, radius };
	b3ShapeCastInput cast = { proxy, translation, maxFraction, pick / 4 % 2 };
	n += putMeshCast( out + n, b3ShapeCastHeightField( h, &cast ) );
	out[n++] = b3OverlapHeightField( h, transform, &proxy );
	out[n++] = b3OverlapHeightField( h, b3Transform_identity, &proxy );

	b3Capsule mover = { p1, points[1], radius };
	b3PlaneResult planes[256];
	int planeCount = b3CollideMoverAndHeightField( planes, 256, h, &mover );
	uint64_t digest = 14695981039346656037ull;
	for ( int i = 0; i < planeCount; ++i )
	{
		digest = digestWords( digest, &planes[i].plane, sizeof( b3Plane ) );
		digest = digestWords( digest, &planes[i].point, sizeof( b3Vec3 ) );
		digest = digestInt( digest, planes[i].triangleIndex );
		digest = digestInt( digest, planes[i].materialIndex );
	}
	out[n++] = (float)planeCount;
	n += putBits( out + n, digest );

	// The reference does not stop when the function returns false.
	QueryTrace trace = { 14695981039346656037ull, 0, 0 };
	b3AABB box = { b3Min( p1, points[1] ), b3Max( p1, points[1] ) };
	b3QueryHeightField( h, box, onMeshTriangle, &trace );
	out[n++] = (float)trace.count;
	n += putBits( out + n, trace.digest );

	// Every triangle with its neighbors.
	int count = 0;
	digest = 14695981039346656037ull;
	for ( int i = 0; i < b3GetHeightFieldTriangleCount( h ); ++i )
	{
		int material = b3GetHeightFieldMaterial( h, i );
		digest = digestInt( digest, material );
		if ( material == B3_HEIGHT_FIELD_HOLE )
		{
			continue;
		}
		b3Triangle t = b3GetHeightFieldTriangle( h, i );
		digest = digestWords( digest, t.vertices, 3 * sizeof( b3Vec3 ) );
		for ( int k = 0; k < 3; ++k )
		{
			b3Vec3 normal = b3Vec3_zero;
			count += b3GetHeightFieldNeighborNormal( h, i, k, &normal );
			digest = digestWords( digest, &normal, sizeof( b3Vec3 ) );
			bool isConvex = b3IsHeightFieldVertexConvex( h, i, k );
			digest = digestInt( digest, isConvex );
			count += 1000 * isConvex;
		}
	}
	out[n++] = (float)count;
	n += putBits( out + n, digest );
	b3DestroyHeightField( h );
	return n;
}

// Fills the inputs of a query and a height field. Most points and lines are
// close to the terrain.
static int fillHeightField( float* in, int c )
{
	float* h = in + 19;
	bool isUniform = randomBits() >> 31;
	for ( int i = 0; i < 3; ++i )
	{
		h[i] = isUniform ? 1.0f : randomRange( 0.3f, 2.0f );
	}
	int countX = 2 + (int)( randomBits() >> 8 ) % 8, countZ = 2 + (int)( randomBits() >> 8 ) % 8;
	int options = (int)( randomBits() >> 8 ) % 32;
	h[3] = c % 3 ? 0.0f : randomRange( -1.5f, 0.0f );
	h[4] = c % 3 ? 0.0f : h[3] + ( c % 13 ? randomRange( 0.0f, 2.0f ) : 0.0f );
	h[5] = (float)countX;
	h[6] = (float)countZ;
	h[7] = (float)options;
	int count = 8;
	int roughness = (int)( randomBits() >> 8 ) % 3;
	for ( int i = 0; i < countX * countZ; ++i )
	{
		h[count++] = roughness == 0 ? randomRange( -1.0f, 1.0f ) : 0.5f * (float)( (int)( randomBits() >> 8 ) % ( 1 + roughness ) );
	}
	for ( int i = 0; i < ( countX - 1 ) * ( countZ - 1 ) && options % 8 > 1 && options / 8 % 2; ++i )
	{
		h[count++] = randomBits() >> 29 ? (float)( ( randomBits() >> 8 ) % 5 ) : (float)B3_HEIGHT_FIELD_HOLE;
	}

	float sizeX = h[0] * (float)( countX - 1 ), sizeZ = h[2] * (float)( countZ - 1 );
	int pick = (int)( randomBits() >> 8 ) % 100000;
	in[0] = (float)pick;
	b3Vec3 p1 = { randomRange( -0.3f, 1.3f ) * sizeX, randomRange( -1.5f, 2.5f ), randomRange( -0.3f, 1.3f ) * sizeZ };
	b3Vec3 p2 = { randomRange( 0.0f, 1.0f ) * sizeX, randomRange( -1.0f, 1.0f ), randomRange( 0.0f, 1.0f ) * sizeZ };
	b3Vec3 translation = b3MulSV( randomRange( 0.5f, 3.0f ), b3Sub( p2, p1 ) );
	switch ( c % 8 )
	{
		case 0:
			translation.x = translation.z = 0.0f;
			break;
		case 1:
			translation.x = 0.0f;
			break;
		case 2:
			translation.z = 0.0f;
			break;
		case 3:
			// On the lines of the grid.
			p1.x = h[0] * (float)( (int)( randomBits() >> 8 ) % countX );
			p1.z = h[2] * (float)( (int)( randomBits() >> 8 ) % countZ );
			translation.x = h[0] * (float)( (int)( randomBits() >> 8 ) % 4 - 2 );
			translation.z = h[2] * (float)( (int)( randomBits() >> 8 ) % 4 - 2 );
			break;
		case 4:
			translation = c % 5 ? translation : b3Vec3_zero;
			break;
	}
	put3( in + 1, p1 );
	float reach = c % 4 ? 0.6f : 3.0f;
	put3( in + 4, (b3Vec3){ randomRange( -reach, reach ), randomRange( -reach, reach ), randomRange( -reach, reach ) } );
	put3( in + 7, translation );
	b3Transform t = { { randomRange( -2.0f, 2.0f ), randomRange( -1.0f, 1.0f ), randomRange( -2.0f, 2.0f ) }, randomQuat() };
	memcpy( in + 10, &t, sizeof( t ) );
	in[17] = pick % 5 == 0 ? 0.0f : randomRange( 0.05f, 1.0f );
	in[18] = pick % 7 == 0 ? 0.4f : 1.0f;
	return 19 + count;
}

static int collideTraceMesh( float* out, const float* f, int count )
{
	int options = (int)f[3], capacity = (int)f[4], k = 5;
	b3Sphere sphere = { { f[5], f[6], f[7] }, f[8] };
	b3HullData* hull = NULL;
	if ( options & 1 )
	{
		k += 4;
	}
	else
	{
		hull = getConvex( f, &k );
	}
	b3Transform transform = get7( f + k );
	k += 7;
	// The fine mesh gives more points than one contact can keep.
	b3MeshData* data = options & 8 ? b3CreateWaveMesh( 24, 24, 0.1f, 0.02f * (float)( options / 16 % 3 ), 0.2f, 0.3f )
								   : createTraceMesh( f + k, count - k );
	if ( data == NULL )
	{
		return 1;
	}
	b3Mesh mesh = { data, { f[0], f[1], f[2] } };
	b3Manifold manifolds[8] = { 0 };
	int manifoldCount = hull ? b3CollideMeshAndHull( manifolds, capacity, &mesh, hull, transform, options & 2, options & 4 )
							 : b3CollideMeshAndSphere( manifolds, capacity, &mesh, &sphere, transform, options & 2, options & 4 );
	int n = 0;
	out[n++] = (float)manifoldCount;
	for ( int i = 0; i < manifoldCount; ++i )
	{
		const b3Manifold* m = manifolds + i;
		n += put3( out + n, m->normal );
		out[n++] = (float)m->pointCount;
		for ( int j = 0; j < m->pointCount; ++j )
		{
			const b3ManifoldPoint* p = m->points + j;
			n += put3( out + n, p->anchorA );
			n += put3( out + n, p->anchorB );
			out[n++] = p->separation;
			n += putBits( out + n, p->featureId );
			out[n++] = (float)p->triangleIndex;
			out[n++] = (float)p->triangleFeature;
			out[n++] = (float)p->meshFlags;
		}
	}
	b3DestroyMesh( data );
	return n;
}

// Puts a shape close to a triangle of the mesh. The points are those of the
// shape.
static b3Transform placeOnMesh( const b3MeshData* data, b3Vec3 scale, const b3Vec3* points, int pointCount, float radius, int c )
{
	static const float gaps[8] = { -0.2f, -0.05f, -0.01f, -0.004f, 0.0f, 0.004f, 0.015f, 0.03f };
	b3MeshTriangle triangle = b3GetMeshTriangles( data )[( randomBits() >> 8 ) % data->triangleCount];
	const b3Vec3* vertices = b3GetMeshVertices( data );
	b3Vec3 p1 = b3Mul( scale, vertices[triangle.index1] );
	b3Vec3 p2 = b3Mul( scale, vertices[triangle.index2] );
	b3Vec3 p3 = b3Mul( scale, vertices[triangle.index3] );
	float u = c % 5 == 0 ? 0.0f : randomRange( 0.0f, 1.0f ), v = c % 5 < 2 ? 0.0f : randomRange( 0.0f, 1.0f );
	b3Vec3 p = b3Lerp( b3Lerp( p1, p2, u ), p3, v );
	b3Vec3 normal = b3Cross( b3Sub( p2, p1 ), b3Sub( p3, p1 ) );
	normal = scale.x * scale.y * scale.z < 0.0f ? b3Neg( normal ) : normal;
	normal = b3LengthSquared( normal ) > 1.0e-8f ? b3Normalize( normal ) : (b3Vec3){ 0.0f, 1.0f, 0.0f };
	b3Quat q = b3Quat_identity;
	switch ( c % 4 )
	{
		case 1:
			q = randomQuat();
			break;
		case 2:
			q = b3MakeQuatFromAxisAngle( randomUnit(), randomRange( -0.05f, 0.05f ) );
			break;
		case 3:
			q = b3ComputeQuatBetweenUnitVectors( (b3Vec3){ 0.0f, 1.0f, 0.0f }, normal );
			break;
	}
	float lowest = FLT_MAX;
	b3Vec3 support = b3Vec3_zero;
	for ( int i = 0; i < pointCount; ++i )
	{
		b3Vec3 point = b3RotateVector( q, points[i] );
		if ( b3Dot( point, normal ) < lowest )
		{
			lowest = b3Dot( point, normal );
			support = point;
		}
	}
	// Either the lowest point or the center of the shape is over the point.
	support = c % 3 == 0 ? b3MulSV( lowest, normal ) : support;
	float gap = gaps[( randomBits() >> 8 ) % 8] + radius;
	return (b3Transform){ b3MulAdd( b3Sub( p, support ), gap, normal ), q };
}

static int fillCollideMesh( float* in, int c )
{
	for ( int i = 0; i < 3; ++i )
	{
		in[i] = c % 4 < 2 ? 1.0f : randomRange( 0.5f, 2.0f );
		in[i] = c % 4 == 3 && randomBits() >> 30 == 0 ? -in[i] : in[i];
	}
	int options = (int)( randomBits() >> 8 ) % 48;
	options = c % 6 ? options & ~8 : options | 8;
	options = c % 5 ? options & ~1 : options | 1;
	options = c % 8 ? options | 4 : options & ~4;
	in[3] = (float)options;
	in[4] = c % 7 ? 8.0f : (float)( 1 + c / 7 % 8 );
	int k = 5;
	const b3Vec3* points = &b3Vec3_zero;
	int pointCount = 1;
	float radius = 0.0f;
	if ( options & 1 )
	{
		k += putSphere( in + k, c );
		points = (const b3Vec3*)( in + 5 );
		radius = in[8];
	}
	else
	{
		k += putConvex( in + k, c / 2 );
		int start = 5;
		b3HullData* hull = getConvex( in, &start );
		points = b3GetHullPoints( hull );
		pointCount = hull->vertexCount;
	}
	int count = k + 7;
	b3MeshData* data;
	if ( options & 8 )
	{
		data = b3CreateWaveMesh( 24, 24, 0.1f, 0.02f * (float)( options / 16 % 3 ), 0.2f, 0.3f );
	}
	else
	{
		count += fillTraceMesh( in + count );
		data = createTraceMesh( in + k + 7, count - k - 7 );
	}
	if ( data != NULL )
	{
		put7( in + k, placeOnMesh( data, (b3Vec3){ in[0], in[1], in[2] }, points, pointCount, radius, c ) );
		b3DestroyMesh( data );
	}
	return count;
}

#define CASES( NAME, COUNT, KINDS, ... )                                                                               \
	do                                                                                                                 \
	{                                                                                                                  \
		printf( "fn %s %d\n", NAME, COUNT );                                                                           \
		for ( int c = 0; c < COUNT; ++c )                                                                              \
		{                                                                                                              \
			float in[512] = { 0 }, out[4096] = { 0 };                                                                   \
			s_degenerate = c == 0;                                                    \
			int inCount = fill( in, KINDS );                                                                           \
			int outCount = 1;                                                                                          \
			__VA_ARGS__;                                                                                               \
			writeCase( in, inCount, out, outCount );                                                                   \
		}                                                                                                              \
	}                                                                                                                  \
	while ( 0 )

static void writeFloats( const float* f, int count )
{
	for ( int i = 0; i < count; ++i )
	{
		uint32_t bits;
		memcpy( &bits, f + i, sizeof( bits ) );
		printf( "%s%08" PRIx32, i == 0 ? "" : " ", bits );
	}
}

static void writeCase( const float* in, int inCount, const float* out, int outCount )
{
	writeFloats( in, inCount );
	printf( " | " );
	writeFloats( out, outCount );
	printf( "\n" );
}

#define N 32
#define F( NAME, KINDS, EXPR ) CASES( NAME, N, KINDS, out[0] = ( EXPR ) )
#define V( NAME, KINDS, PUT, EXPR ) CASES( NAME, N, KINDS, outCount = PUT( out, EXPR ) )

#define STALE_CONFLICT_POINTS \
	{ \
		{ 2.99999976f, 1.99999988f, -1.44542867e-07f }, \
		{ 1.00000012f, 3.99999976f, 3.0f }, \
		{ 1.99999988f, 1.0f, 4.0f }, \
		{ 3.00000024f, 3.0f, 2.53285435e-07f }, \
		{ 3.0f, 1.99999988f, 4.0f }, \
		{ 1.00000012f, 2.0f, 2.00000024f }, \
		{ 2.0f, 2.0f, 3.00000024f }, \
		{ 1.00000024f, 1.19290064e-07f, 1.00000024f }, \
		{ 4.0f, 4.00000048f, 2.00000024f }, \
		{ 9.19419776e-08f, 1.00000024f, 2.99999976f }, \
		{ 2.0f, 2.0f, 1.00000024f }, \
		{ 4.0f, 4.0f, 3.0f }, \
		{ 2.99999976f, 2.99999976f, 4.0f }, \
		{ 1.00000024f, 4.0f, 8.49813944e-08f }, \
		{ 3.99999976f, 2.99999976f, 1.34062816e-07f }, \
		{ 2.99999976f, 3.00000024f, 4.0f }, \
		{ 2.99999976f, 4.0f, 1.00000024f }, \
		{ 5.21144656e-08f, 0.999999881f, 2.0f }, \
		{ 3.99999976f, 2.99999976f, 4.0f }, \
		{ 2.00000024f, 2.0f, 1.99999988f }, \
	}

int main( void )
{
#if defined( _WIN32 )
	_setmode( _fileno( stdout ), _O_BINARY );
#endif
	printf( "# box3d-go conformance trace v1 name=math ref=804557e cc=gcc-%s\n", __VERSION__ );

	b3SetLogFcn( ignoreLog );

	CASES( "atan2", 512, "ss", out[0] = b3Atan2( in[0], in[1] ) );
	CASES( "unwindAngle", 256, "r", out[0] = b3UnwindAngle( in[0] ) );
	CASES( "computeCosSin", 512, "r", {
		b3CosSin cs = b3ComputeCosSin( in[0] );
		out[0] = cs.cosine;
		out[1] = cs.sine;
		outCount = 2;
	} );

	F( "lerpFloat", "ssa", b3LerpFloat( in[0], in[1], in[2] ) );
	V( "add", "vv", put3, b3Add( get3( in ), get3( in + 3 ) ) );
	V( "sub", "vv", put3, b3Sub( get3( in ), get3( in + 3 ) ) );
	V( "mul", "vv", put3, b3Mul( get3( in ), get3( in + 3 ) ) );
	V( "mulSV", "sv", put3, b3MulSV( in[0], get3( in + 1 ) ) );
	V( "mulAdd", "vsv", put3, b3MulAdd( get3( in ), in[3], get3( in + 4 ) ) );
	V( "mulSub", "vsv", put3, b3MulSub( get3( in ), in[3], get3( in + 4 ) ) );
	V( "cross", "vv", put3, b3Cross( get3( in ), get3( in + 3 ) ) );
	V( "modifiedCross", "vv", put3, b3ModifiedCross( get3( in ), get3( in + 3 ) ) );
	F( "dot", "vv", b3Dot( get3( in ), get3( in + 3 ) ) );
	F( "length", "v", b3Length( get3( in ) ) );
	F( "distance", "vv", b3Distance( get3( in ), get3( in + 3 ) ) );
	F( "distanceSquared", "vv", b3DistanceSquared( get3( in ), get3( in + 3 ) ) );
	V( "normalize", "v", put3, b3Normalize( get3( in ) ) );
	CASES( "getLengthAndNormalize", N, "v", outCount = 1 + put3( out + 1, b3GetLengthAndNormalize( out, get3( in ) ) ) );
	V( "perp", "u", put3, b3Perp( get3( in ) ) );
	V( "arbitraryPerp", "u", put3, b3ArbitraryPerp( get3( in ) ) );
	V( "lerp", "vva", put3, b3Lerp( get3( in ), get3( in + 3 ), in[6] ) );
	V( "blend2", "svsv", put3, b3Blend2( in[0], get3( in + 1 ), in[4], get3( in + 5 ) ) );
	V( "blend3", "svsvsv", put3, b3Blend3( in[0], get3( in + 1 ), in[4], get3( in + 5 ), in[8], get3( in + 9 ) ) );
	V( "abs", "v", put3, b3Abs( get3( in ) ) );
	V( "sign", "v", put3, b3Sign( get3( in ) ) );
	V( "min", "vv", put3, b3Min( get3( in ), get3( in + 3 ) ) );
	V( "max", "vv", put3, b3Max( get3( in ), get3( in + 3 ) ) );
	V( "clamp", "vvv", put3, b3Clamp( get3( in ), get3( in + 3 ), get3( in + 6 ) ) );
	V( "safeScale", "v", put3, b3SafeScale( get3( in ) ) );
	V( "clampLength", "vp", put3, b3ClampLength( get3( in ), in[3] ) );
	F( "scalarTripleProduct", "vvv", b3ScalarTripleProduct( get3( in ), get3( in + 3 ), get3( in + 6 ) ) );
	F( "majorAxis", "v", (float)b3MajorAxis( get3( in ) ) );
	F( "minElement", "v", b3MinElement( get3( in ) ) );
	F( "maxElement", "v", b3MaxElement( get3( in ) ) );
	F( "signedVolume", "vvvv", b3SignedVolume( get3( in ), get3( in + 3 ), get3( in + 6 ), get3( in + 9 ) ) );

	V( "rotateVector", "qv", put3, b3RotateVector( get4( in ), get3( in + 4 ) ) );
	V( "invRotateVector", "qv", put3, b3InvRotateVector( get4( in ), get3( in + 4 ) ) );
	F( "dotQuat", "qq", b3DotQuat( get4( in ), get4( in + 4 ) ) );
	V( "mulQuat", "qq", put4, b3MulQuat( get4( in ), get4( in + 4 ) ) );
	V( "invMulQuat", "qq", put4, b3InvMulQuat( get4( in ), get4( in + 4 ) ) );
	V( "normalizeQuat", "vs", put4, b3NormalizeQuat( get4( in ) ) );
	V( "makeQuatFromAxisAngle", "ur", put4, b3MakeQuatFromAxisAngle( get3( in ), in[3] ) );
	CASES( "getAxisAngle", N, "q", outCount = 1 + put3( out + 1, b3GetAxisAngle( out, get4( in ) ) ) );
	F( "getQuatAngle", "q", b3GetQuatAngle( get4( in ) ) );
	CASES( "makeQuatFromMatrix", 64, "q", {
		// The input is the quaternion of the matrix, so that every matrix is
		// a rotation.
		b3Matrix3 m = b3MakeMatrixFromQuat( get4( in ) );
		outCount = put4( out, b3MakeQuatFromMatrix( &m ) );
	} );
	V( "computeQuatBetweenUnitVectors", "uo", put4, b3ComputeQuatBetweenUnitVectors( get3( in ), get3( in + 3 ) ) );
	F( "getTwistAngle", "q", b3GetTwistAngle( get4( in ) ) );
	F( "getSwingAngle", "q", b3GetSwingAngle( get4( in ) ) );
	V( "nlerp", "qqa", put4, b3NLerp( get4( in ), get4( in + 4 ), in[8] ) );
	V( "quatFromExponentialMap", "v", put4, b3QuatFromExponentialMap( get3( in ) ) );
	V( "integrateRotation", "qv", put4, b3IntegrateRotation( get4( in ), get3( in + 4 ) ) );
	V( "deltaQuatToRotation", "qq", put3, b3DeltaQuatToRotation( get4( in ), get4( in + 4 ) ) );

	V( "mulTransforms", "tt", put7, b3MulTransforms( get7( in ), get7( in + 7 ) ) );
	V( "invMulTransforms", "tt", put7, b3InvMulTransforms( get7( in ), get7( in + 7 ) ) );
	V( "invertTransform", "t", put7, b3InvertTransform( get7( in ) ) );
	V( "transformPoint", "tv", put3, b3TransformPoint( get7( in ), get3( in + 7 ) ) );
	V( "invTransformPoint", "tv", put3, b3InvTransformPoint( get7( in ), get3( in + 7 ) ) );

	F( "det", "m", b3Det( get9( in ) ) );
	V( "mulMV", "mv", put3, b3MulMV( get9( in ), get3( in + 9 ) ) );
	V( "addMM", "mm", put9, b3AddMM( get9( in ), get9( in + 9 ) ) );
	V( "subMM", "mm", put9, b3SubMM( get9( in ), get9( in + 9 ) ) );
	V( "mulSM", "sm", put9, b3MulSM( in[0], get9( in + 1 ) ) );
	V( "mulMM", "mm", put9, b3MulMM( get9( in ), get9( in + 9 ) ) );
	V( "invertMatrix", "m", put9, b3InvertMatrix( get9( in ) ) );
	V( "invertT", "i", put9, b3InvertT( get9( in ) ) );
	V( "solve3", "mv", put3, b3Solve3( get9( in ), get3( in + 9 ) ) );
	V( "absMat3", "m", put9, b3AbsMatrix3( get9( in ) ) );
	V( "makeMatrixFromQuat", "q", put9, b3MakeMatrixFromQuat( get4( in ) ) );
	V( "steiner", "pv", put9, b3Steiner( in[0], get3( in + 1 ) ) );
	V( "sphereInertia", "pp", put9, b3SphereInertia( in[0], in[1] ) );
	V( "cylinderInertia", "ppp", put9, b3CylinderInertia( in[0], in[1], in[2] ) );
	V( "boxInertia", "pvv", put9, b3BoxInertia( in[0], get3( in + 1 ), get3( in + 4 ) ) );
	V( "transformInertia", "tip", put9, b3TransformInertia( get7( in ), get9( in + 7 ), in[16] ) );
	F( "maxAbsRowSum", "m", b3MaxAbsRowSum( get9( in ) ) );

	V( "normalizePlane", "us", putPlane, b3NormalizePlane( getPlane( in ) ) );
	V( "makePlaneFromPoints", "vvv", putPlane, b3MakePlaneFromPoints( get3( in ), get3( in + 3 ), get3( in + 6 ) ) );
	V( "transformPlane", "tus", putPlane, b3TransformPlane( get7( in ), getPlane( in + 7 ) ) );
	F( "planeSeparation", "usv", b3PlaneSeparation( getPlane( in ), get3( in + 4 ) ) );

	F( "springDamper", "ppssa", b3SpringDamper( in[0], in[1], in[2], in[3], in[4] ) );
	V( "pointToSegmentDistance", "vvv", put3, b3PointToSegmentDistance( get3( in ), get3( in + 3 ), get3( in + 6 ) ) );
	CASES( "lineDistance", 64, "vuvu", {
		// Parallel lines have their own branch.
		if ( c % 8 == 0 )
		{
			put3( in + 9, b3Neg( get3( in + 3 ) ) );
		}
		outCount = putSegment( out, b3LineDistance( get3( in ), get3( in + 3 ), get3( in + 6 ), get3( in + 9 ) ) );
	} );
	CASES( "segmentDistance", 256, "vvvv", {
		// A segment can be a point, which has its own branch.
		if ( c % 8 == 0 )
		{
			put3( in + 3, get3( in ) );
		}
		if ( c % 16 < 2 )
		{
			put3( in + 9, get3( in + 6 ) );
		}
		outCount = putSegment( out, b3SegmentDistance( get3( in ), get3( in + 3 ), get3( in + 6 ), get3( in + 9 ) ) );
	} );

	F( "length2", "2", b3Length2( get2( in ) ) );
	F( "cross2", "22", b3Cross2( get2( in ), get2( in + 2 ) ) );
	F( "distanceSquared2", "22", b3DistanceSquared2( get2( in ), get2( in + 2 ) ) );
	V( "mulAdd2", "2s2", put2, b3MulAdd2( get2( in ), in[2], get2( in + 3 ) ) );
	V( "mulSub2", "2s2", put2, b3MulSub2( get2( in ), in[2], get2( in + 3 ) ) );
	V( "mulMV2", "222", put2, b3MulMV2( (b3Matrix2){ get2( in ), get2( in + 2 ) }, get2( in + 4 ) ) );
	V( "solve2", "222", put2, b3Solve2( (b3Matrix2){ get2( in ), get2( in + 2 ) }, get2( in + 4 ) ) );
	CASES( "invert2", N, "22", {
		b3Matrix2 m = b3Invert2( (b3Matrix2){ get2( in ), get2( in + 2 ) } );
		put2( out, m.cx );
		outCount = 2 + put2( out + 2, m.cy );
	} );

	CASES( "makeAABB", N, "vvvp", {
		b3Vec3 points[3] = { get3( in ), get3( in + 3 ), get3( in + 6 ) };
		outCount = put6( out, b3MakeAABB( points, 3, in[9] ) );
	} );
	CASES( "aabbContains", 256, "BB", {
		// Most pairs on the grid are not nested, so make the second box small.
		if ( c % 2 == 0 )
		{
			put3( in + 9, get3( in + 6 ) );
		}
		out[0] = (float)b3AABB_Contains( get6( in ), get6( in + 6 ) );
	} );
	CASES( "aabbOverlaps", 256, "BB", out[0] = (float)b3AABB_Overlaps( get6( in ), get6( in + 6 ) ) );
	F( "aabbArea", "b", b3AABB_Area( get6( in ) ) );
	F( "perimeter", "b", b3Perimeter( get6( in ) ) );
	V( "aabbCenter", "b", put3, b3AABB_Center( get6( in ) ) );
	V( "aabbExtents", "b", put3, b3AABB_Extents( get6( in ) ) );
	V( "aabbUnion", "bb", put6, b3AABB_Union( get6( in ), get6( in + 6 ) ) );
	V( "aabbInflate", "bs", put6, b3AABB_Inflate( get6( in ), in[6] ) );
	V( "aabbTransform", "tb", put6, b3AABB_Transform( get7( in ), get6( in + 7 ) ) );
	V( "offsetAABB", "bv", put6, b3OffsetAABB( get6( in ), get3( in + 6 ) ) );
	V( "closestPointToAABB", "vb", put3, b3ClosestPointToAABB( get3( in ), get6( in + 3 ) ) );
	V( "farthestPointOnAABB", "Bg", put3, b3FarthestPointOnAABB( get6( in ), get3( in + 6 ) ) );
	CASES( "enlargeAABB", 128, "BB", {
		// An equal bound stays as it is, down to the sign of a zero.
		b3AABB a = get6( in );
		if ( c % 4 == 1 )
		{
			put6( in + 6, a );
		}
		else if ( c % 4 == 2 )
		{
			put3( in + 6, a.lowerBound );
		}
		for ( int i = 6; i < 12; ++i )
		{
			in[i] = in[i] == 0.0f ? -0.0f : in[i];
		}
		out[6] = (float)b3EnlargeAABB( &a, get6( in + 6 ) );
		outCount = 1 + put6( out, a );
	} );
	CASES( "rayCastAABB", 128, "bvv", {
		out[2] = (float)b3RayCastAABB( get6( in ), get3( in + 6 ), get3( in + 9 ), out, out + 1 );
		outCount = 3;
	} );
	CASES( "rayCastAABBGrid", 512, "Bgg", {
		out[2] = (float)b3RayCastAABB( get6( in ), get3( in + 6 ), get3( in + 9 ), out, out + 1 );
		outCount = 3;
	} );

	CASES( "sphereMass", N, "vpp", outCount = putMass( out, b3ComputeSphereMass( &(b3Sphere){ get3( in ), in[3] }, in[4] ) ) );
	CASES( "capsuleMass", N, "vvpp", {
		b3Capsule capsule = getCapsule( in );
		outCount = putMass( out, b3ComputeCapsuleMass( &capsule, in[7] ) );
	} );
	CASES( "sphereAABB", N, "tvp", {
		b3Sphere sphere = getSphere( in + 7 );
		outCount = put6( out, b3ComputeSphereAABB( &sphere, get7( in ) ) );
	} );
	CASES( "sweptSphereAABB", N, "ttvp", {
		b3Sphere sphere = getSphere( in + 14 );
		outCount = put6( out, b3ComputeSweptSphereAABB( &sphere, get7( in ), get7( in + 7 ) ) );
	} );
	CASES( "capsuleAABB", N, "tvvp", {
		b3Capsule capsule = getCapsule( in + 7 );
		outCount = put6( out, b3ComputeCapsuleAABB( &capsule, get7( in ) ) );
	} );
	CASES( "sweptCapsuleAABB", N, "ttvvp", {
		b3Capsule capsule = getCapsule( in + 14 );
		outCount = put6( out, b3ComputeSweptCapsuleAABB( &capsule, get7( in ), get7( in + 7 ) ) );
	} );

	CASES( "rayCastSphere", 512, "gp", {
		in[3] = randomRange( 0.1f, 2.0f );
		inCount += putRay( in + 4, c, get3( in ) );
		b3Sphere sphere = getSphere( in );
		b3RayCastInput ray = getRay( in + 4 );
		outCount = putCast( out, b3RayCastSphere( &sphere, &ray ) );
	} );
	CASES( "rayCastHollowSphere", 256, "gp", {
		in[3] = randomRange( 0.1f, 2.0f );
		inCount += putRay( in + 4, c, get3( in ) );
		// The maximum fraction of this function is a distance.
		in[10] *= 6.0f;
		b3Sphere sphere = getSphere( in );
		b3RayCastInput ray = getRay( in + 4 );
		outCount = putCast( out, b3RayCastHollowSphere( &sphere, &ray ) );
	} );
	CASES( "rayCastCapsule", 1024, "ggp", {
		in[6] = randomRange( 0.1f, 2.0f );
		b3Vec3 axis = b3Sub( get3( in + 3 ), get3( in ) );
		inCount += putRay( in + 7, c, b3MulAdd( get3( in ), randomRange( -0.5f, 1.5f ), axis ) );
		if ( c % 8 == 7 )
		{
			// A ray parallel to the axis, or almost.
			b3Vec3 tilt = { randomRange( -1, 1 ), randomRange( -1, 1 ), randomRange( -1, 1 ) };
			put3( in + 10, b3MulAdd( b3MulSV( c % 16 == 7 ? 4.0f : -4.0f, axis ), c % 32 < 16 ? 0.0f : 2e-4f, tilt ) );
		}
		b3Capsule capsule = getCapsule( in );
		b3RayCastInput ray = getRay( in + 7 );
		outCount = putCast( out, b3RayCastCapsule( &capsule, &ray ) );
	} );

	// Grid points put many movers on the center of the shape.
	CASES( "collideMoverAndSphere", 256, "gpggp", {
		b3Sphere sphere = getSphere( in );
		b3Capsule mover = getCapsule( in + 4 );
		b3PlaneResult r = { 0 };
		int count = b3CollideMoverAndSphere( &r, &sphere, &mover );
		outCount = putPlaneResult( out, count, r );
	} );
	CASES( "collideMoverAndCapsule", 256, "ggpggp", {
		b3Capsule capsule = getCapsule( in );
		b3Capsule mover = getCapsule( in + 7 );
		b3PlaneResult r = { 0 };
		int count = b3CollideMoverAndCapsule( &r, &capsule, &mover );
		outCount = putPlaneResult( out, count, r );
	} );

	// Rays that start on the surface: zero, away, along and parallel.
	static const b3Vec3 surfaceRays[4] = { { 0, 0, 0 }, { 0, 3, 0 }, { 3, 0, 0 }, { -3, 0, 0 } };
	CASES( "rayCastSphereSurface", 4, "", {
		b3Sphere sphere = { { 0, 0, 0 }, 1 };
		b3RayCastInput ray = { { 0, 1, 0 }, surfaceRays[c], 1 };
		in[3] = 1.0f;
		in[5] = 1.0f;
		put3( in + 7, ray.translation );
		in[10] = 1.0f;
		inCount = 11;
		outCount = putCast( out, b3RayCastSphere( &sphere, &ray ) );
	} );
	CASES( "rayCastCapsuleSurface", 4, "", {
		b3Capsule capsule = { { -2, 0, 0 }, { 2, 0, 0 }, 1 };
		b3RayCastInput ray = { { 0, 1, 0 }, surfaceRays[c], 1 };
		in[0] = -2.0f;
		in[3] = 2.0f;
		in[6] = 1.0f;
		in[8] = 1.0f;
		put3( in + 10, ray.translation );
		in[13] = 1.0f;
		inCount = 14;
		outCount = putCast( out, b3RayCastCapsule( &capsule, &ray ) );
	} );

	// A cloud can span no volume, and then the hull is NULL.
	CASES( "createHull", 450, "", {
		inCount = putCloud( in, c );
		outCount = putHull( out, createCloudHull( in, inCount ) );
	} );
	CASES( "cloneAndTransformHull", 128, "tv", {
		// Half of the scales mirror the hull, and some are below the minimum.
		put3( in + 7, (b3Vec3){ randomRange( -2, 2 ), randomRange( -2, 2 ), c % 8 == 0 ? 0.0f : randomRange( -2, 2 ) } );
		int count = putCloud( in + 10, c );
		inCount += count;
		b3HullData* hull = createCloudHull( in + 10, count );
		outCount = putHull( out, b3CloneAndTransformHull( hull, get7( in ), get3( in + 7 ) ) );
	} );
	CASES( "hullQueries", 256, "ttg", {
		// The direction is on a grid, so that vertices and faces tie.
		b3Vec3 direction = get3( in + 14 );
		inCount += putRay( in + 17, c, b3MulSV( 0.5f, gridPoint() ) );
		int count = putCloud( in + 24, c );
		b3RayCastInput ray = getRay( in + 17 );
		b3HullData* hull = createCloudHull( in + 24, count );
		inCount += count;
		if ( hull != NULL )
		{
			int n = putCast( out, b3RayCastHull( hull, &ray ) );
			out[n++] = (float)b3FindHullSupportVertex( hull, direction );
			out[n++] = (float)b3FindHullSupportFace( hull, direction );
			n += putMass( out + n, b3ComputeHullMass( hull, 2.5f ) );
			n += put6( out + n, b3ComputeHullAABB( hull, get7( in ) ) );
			n += put6( out + n, b3ComputeSweptHullAABB( hull, get7( in ), get7( in + 7 ) ) );
			b3ShapeExtent extent = b3ComputeHullExtent( hull, direction );
			out[n++] = extent.minExtent;
			n += put3( out + n, extent.maxExtent );
			out[n++] = b3ComputeHullProjectedArea( hull, direction );
			outCount = n;
		}
	} );

	CASES( "createCylinder", 64, "pps", {
		in[3] = (float)( 3 + c % 30 );
		inCount = 4;
		outCount = putHull( out, b3CreateCylinder( in[0], in[1], in[2], (int)in[3] ) );
	} );
	CASES( "createCone", 64, "ppp", {
		in[3] = (float)( 4 + c % 29 );
		inCount = 4;
		outCount = putHull( out, b3CreateCone( in[0], in[1], in[2], (int)in[3] ) );
	} );
	CASES( "createRock", 16, "p", outCount = putHull( out, b3CreateRock( in[0] ) ) );
	CASES( "createComplexHull", 16, "p", outCount = putHull( out, b3CreateComplexHull( in[0] ) ) );

	// The first case is a box below the smallest half width.
	CASES( "makeTransformedBoxHull", N, "pppt", {
		in[0] = c == 0 ? 0.0f : in[0];
		b3BoxHull box = b3MakeTransformedBoxHull( in[0], in[1], in[2], get7( in + 3 ) );
		outCount = putHull( out, &box.base );
	} );
	CASES( "makeScaledBoxHull", N, "pppt", {
		inCount += put3( in + 10, (b3Vec3){ randomRange( -2, 2 ), randomRange( -2, 2 ), c % 2 ? 1.0f : randomRange( -2, 2 ) } );
		b3BoxHull box = b3MakeScaledBoxHull( get3( in ), get7( in + 3 ), get3( in + 10 ) );
		outCount = putHull( out, &box.base );
	} );

	// Noise near the tolerance makes the builder merge faces in its rare ways.
	// The wide slabs pass the linear slop and fail the relative width.
	CASES( "createNoisyHull", 300, "", {
		static const float noises[4] = { 3e-7f, 3e-6f, 1e-4f, 1e-2f };
		float noise = noises[randomBits() >> 30];
		float scale = c % 2 ? 10.0f : 1.0f;
		int count = 8 + (int)( randomBits() >> 8 ) % 28;
		in[0] = (float)B3_MAX_HULL_VERTICES;
		for ( int i = 0; i < count; ++i )
		{
			b3Vec3 p = { randomRange( -1, 1 ), randomRange( -1, 1 ), randomRange( -1, 1 ) };
			b3Vec3 n = { noise * randomRange( -1, 1 ), noise * randomRange( -1, 1 ), noise * randomRange( -1, 1 ) };
			switch ( c % 5 )
			{
				case 0: p.y *= randomRange( 0.0f, 0.0014f ); break;
				case 1: p = b3Add( gridPoint(), n ); break;
				case 2: p = b3Add( b3Sign( p ), n ); break;
				case 3: p = (b3Vec3){ ( p.x < 0.0f ? -1.0f : 1.0f ) + n.x, p.y, p.z }; break;
				case 4:
				{
					b3CosSin cs = b3ComputeCosSin( 0.39269908f * (float)( i % 16 ) );
					p = (b3Vec3){ cs.cosine + n.x, 0.5f * (float)( i % 3 ) + n.y, cs.sine + n.z };
					break;
				}
			}
			put3( in + 1 + 3 * i, b3MulSV( scale, p ) );
		}
		inCount = 1 + 3 * count;
		outCount = putHull( out, createCloudHull( in, inCount ) );
	} );

	// In this cloud a neighbor loses a vertex in a merge, and its farthest
	// conflict changes.
	CASES( "createStaleConflictHull", 1, "", {
		static const b3Vec3 points[] = STALE_CONFLICT_POINTS;
		in[0] = (float)B3_MAX_HULL_VERTICES;
		memcpy( in + 1, points, sizeof( points ) );
		inCount = 1 + (int)( 3 * sizeof( points ) / sizeof( points[0] ) );
		outCount = putHull( out, createCloudHull( in, inCount ) );
	} );

	// The definitions and the order of their enumerations.
	CASES( "defaultDefinitions", 1, "", {
		(void)in;
		int n = 0;
		b3WorldDef w = b3DefaultWorldDef();
		n += put3( out + n, w.gravity );
		float world[] = { w.restitutionThreshold, (float)w.restitutionIterations, w.enableRestitutionPropagation, w.hitEventThreshold,
						  w.contactHertz, w.contactDampingRatio, w.contactSpeed, w.maximumLinearSpeed, w.isotropicInertiaTolerance,
						  w.enableSleep, w.enableContinuous };
		memcpy( out + n, world, sizeof( world ) );
		n += 11;

		b3BodyDef b = b3DefaultBodyDef();
		out[n++] = (float)b.type;
		n += put7( out + n, (b3Transform){ b.position, b.rotation } );
		n += put3( out + n, b.linearVelocity );
		n += put3( out + n, b.angularVelocity );
		float body[] = { b.linearDamping, b.angularDamping, b.gravityScale, b.sleepThreshold, b.safetyFactor, b.fixedRotation,
						 b.enableSleep, b.isAwake, b.isBullet, b.isEnabled, b.allowFastRotation, b.enableContactRecycling };
		memcpy( out + n, body, sizeof( body ) );
		n += 12;

		b3ShapeDef s = b3DefaultShapeDef();
		b3SurfaceMaterial m = s.baseMaterial;
		float shape[] = { m.friction, m.restitution, m.rollingResistance, (float)m.userMaterialId, (float)m.customColor, s.density,
						  s.explosionScale, s.enableCustomFiltering, s.isSensor, s.enableSensorEvents, s.enableContactEvents,
						  s.enableHitEvents, s.enablePreSolveEvents, s.invokeContactCreation, s.updateBodyMass,
						  s.enableSpeculativeContact };
		memcpy( out + n, shape, sizeof( shape ) );
		n += 16;
		n += put3( out + n, m.tangentVelocity );

		b3QueryFilter q = b3DefaultQueryFilter();
		n += putFilter( out + n, s.filter.categoryBits, s.filter.maskBits, s.filter.groupIndex );
		n += putFilter( out + n, q.categoryBits, q.maskBits, (int)q.id );

		float types[] = { b3_staticBody, b3_kinematicBody, b3_dynamicBody, b3_bodyTypeCount, b3_capsuleShape, b3_compoundShape,
						  b3_heightShape, b3_hullShape, b3_meshShape, b3_sphereShape, b3_shapeTypeCount };
		memcpy( out + n, types, sizeof( types ) );
		outCount = n + 11;
	} );

	// Each case creates a body with three shapes, removes one, moves the body
	// and then replaces its mass.
	CASES( "bodyLifetime", 132, "", {
		inCount = putBodyLifetime( in, c );
		outCount = bodyLifetime( out, in );
	} );
	CASES( "worldLinks", 64, "", {
		inCount = 40 + 3 * c;
		inCount &= ~1;
		for ( int i = 0; i < inCount; i += 2 )
		{
			in[i] = (float)( ( randomBits() >> 8 ) % 16 );
			in[i + 1] = (float)( ( randomBits() >> 8 ) % 1000 );
		}
		outCount = worldLinks( out, in, inCount );
	} );

	CASES( "bodySteps", 156, "", {
		inCount = putBodySteps( in, c );
		outCount = bodySteps( out, in );
	} );
	CASES( "worldSteps", 24, "", {
		inCount = 140;
		for ( int i = 0; i < inCount; ++i )
		{
			in[i] = i % 7 == 0 ? (float)( ( randomBits() >> 8 ) % 84 ) : randomRange( -8.0f, 8.0f );
		}
		outCount = worldSteps( out, in );
	} );

	CASES( "shapeDistance", 400, "", {
		inCount = putProxy( in, c );
		inCount += putProxy( in + inCount, c / 6 );
		if ( c % 20 == 7 )
		{
			// A segment that goes exactly through a point.
			float cross[] = { 2, 0, -1, 0, 0, 1, 0, 0, 1, 0.1f, 0, 0, 0 };
			memcpy( in, cross, sizeof( cross ) );
			inCount = 13;
		}
		float gap = c % 7 == 0 ? randomRange( -0.5f, 0.0f ) : c % 7 == 1 ? 0.001f : randomRange( 0.0f, 3.0f );
		b3Transform xf = c % 11 == 3 || c % 20 == 7 ? b3Transform_identity : placeProxy( in, gap );
		inCount += put7( in + inCount, xf );
		in[inCount++] = (float)( c % 2 );
		xf.p = b3MulAdd( xf.p, c % 5 == 0 ? 1.0f : 0.02f, randomVector() );
		xf.q = b3IntegrateRotation( xf.q, b3MulSV( c % 5 == 1 ? 0.5f : c % 5 == 2 ? 5.0f : 0.02f, randomVector() ) );
		inCount += put7( in + inCount, xf );
		outCount = shapeDistance( out, in );
	} );
	CASES( "shapeCast", 400, "", {
		inCount = putProxy( in, c );
		inCount += putProxy( in + inCount, c / 6 );
		int n = 0;
		b3ShapeCastPairInput input = { 0 };
		input.proxyA = getProxy( in, &n );
		input.proxyB = getProxy( in, &n );
		float radii = input.proxyA.radius + input.proxyB.radius;
		float gap = c % 4 == 0 ? randomRange( 0.0f, 0.02f ) : c % 4 == 1 ? radii + randomRange( -0.02f, 0.02f ) : radii + 2.0f;
		input.transform = placeProxy( in, gap );
		input.translationB = b3Add( b3MulSV( c % 9 == 4 ? 0.3f : -1.5f, input.transform.p ), randomVector() );
		if ( c % 8 == 0 )
		{
			input.translationB = b3MulSV( 0.005f, input.translationB );
		}
		input.maxFraction = c % 3 == 2 ? randomRange( 0.0f, 1.0f ) : 1.0f;
		input.canEncroach = c % 5 < 3;
		inCount += put7( in + inCount, input.transform );
		inCount += put3( in + inCount, input.translationB );
		in[inCount++] = input.maxFraction;
		in[inCount++] = (float)input.canEncroach;
		outCount = putCastSteps( out, b3ShapeCast( &input ) );
	} );
	CASES( "timeOfImpact", 600, "", {
		inCount = putProxy( in, c );
		inCount += putProxy( in + inCount, c / 6 );
		float gap = c % 10 == 0 ? randomRange( -0.3f, 0.01f ) : c % 10 == 1 ? randomRange( 0.0f, 0.6f ) : randomRange( 0.5f, 3.0f );
		b3Transform xf = placeProxy( in, gap );
		b3Transform world = { b3MulSV( c % 3 ? 10.0f : 1000.0f, randomVector() ), randomQuat() };
		float angle = c % 4 == 0 ? 0.0f : c % 4 == 1 ? randomRange( -3.0f, 3.0f ) : randomRange( -0.7f, 0.7f );
		b3Vec3 d = b3RotateVector( world.q, b3MulSV( randomRange( -0.5f, -2.0f ), xf.p ) );
		d = b3Add( d, b3MulSV( 0.3f, randomVector() ) );
		b3Vec3 center = c % 2 ? b3MulSV( 0.3f, randomVector() ) : b3Vec3_zero;
		inCount += putSweep( in + inCount, world, center, b3MulSV( c % 5 ? 0.0f : 1.0f, randomVector() ), c % 3 ? 0.0f : angle );
		inCount += putSweep( in + inCount, b3MulTransforms( world, xf ), center, d, angle );
		in[inCount++] = c % 6 == 5 ? randomRange( 0.1f, 1.0f ) : 1.0f;

		int n = 0;
		b3TOIInput input = { 0 };
		input.proxyA = getProxy( in, &n );
		input.proxyB = getProxy( in, &n );
		input.sweepA = getSweep( in + n );
		input.sweepB = getSweep( in + n + 17 );
		input.maxFraction = in[n + 34];
		b3TOIOutput r = b3TimeOfImpact( &input );
		out[0] = (float)r.state;
		put3( out + 1, r.point );
		put3( out + 4, r.normal );
		out[7] = r.fraction;
		out[8] = r.distance;
		out[9] = (float)r.distanceIterations;
		out[10] = (float)r.pushBackIterations;
		out[11] = (float)r.rootIterations;
		outCount = 12 + put7( out + 12, b3GetSweepTransform( &input.sweepB, 0.3f ) );
	} );
	CASES( "shapeQueries", 120, "", {
		b3Capsule capsule = { randomVector(), randomVector(), randomRange( 0.05f, 0.5f ) };
		b3Vec3 half = { randomRange( 0.2f, 1.0f ), randomRange( 0.2f, 1.0f ), randomRange( 0.2f, 1.0f ) };
		b3Sphere sphere = { capsule.center1, capsule.radius };
		b3BoxHull box = b3MakeBoxHull( half.x, half.y, half.z );
		inCount = putProxy( in, c );
		inCount += put7( in + inCount, ( b3Transform ){ b3MulSV( c % 2 ? 0.5f : 1.0f, randomVector() ), randomQuat() } );
		inCount += put3( in + inCount, capsule.center1 );
		inCount += put3( in + inCount, capsule.center2 );
		in[inCount++] = capsule.radius;
		inCount += put3( in + inCount, half );
		inCount += put3( in + inCount, b3MulSV( -3.0f, randomVector() ) );

		int n = 0;
		b3ShapeProxy proxy = getProxy( in, &n );
		b3Transform xf = get7( in + n );
		b3ShapeCastInput input = { proxy, get3( in + n + 17 ), 1.0f, c % 3 == 0 };
		in[inCount++] = (float)input.canEncroach;
		out[0] = (float)b3OverlapSphere( &sphere, xf, &proxy );
		out[1] = (float)b3OverlapCapsule( &capsule, xf, &proxy );
		out[2] = (float)b3OverlapHull( &box.base, xf, &proxy );
		outCount = 3 + putCastSteps( out + 3, b3ShapeCastSphere( &sphere, &input ) );
		outCount += putCastSteps( out + outCount, b3ShapeCastCapsule( &capsule, &input ) );
		outCount += putCastSteps( out + outCount, b3ShapeCastHull( &box.base, &input ) );
		b3PlaneResult plane = { 0 };
		int planeCount = b3CollideMoverAndHull( &plane, &box.base, &capsule );
		outCount += putPlaneResult( out + outCount, planeCount, plane );
	} );
	CASES( "closestPointOnTriangle", 200, c % 2 ? "gggg" : "vvvv", {
		b3TrianglePoint r = b3ClosestPointOnTriangle( get3( in ), get3( in + 3 ), get3( in + 6 ), get3( in + 9 ) );
		outCount = put3( out, r.point );
		out[outCount++] = (float)r.feature;
	} );

	CASES( "solveSimplex", 300, "", {
		in[0] = (float)( 2 + c % 3 );
		inCount = 1;
		b3Vec3 center = b3MulSV( 0.5f, randomVector() );
		for ( int i = 0; i < (int)in[0]; ++i )
		{
			b3Vec3 w = c % 4 == 0 ? gridPoint() : b3Add( center, randomVector() );
			w.z = c % 8 == 0 ? 0.0f : w.z;
			inCount += put3( in + inCount, w );
		}
		outCount = solveSimplex( out, in );
	} );
	CASES( "separation", 240, "", {
		// A box against a box, or against a cloud, with any three vertices.
		inCount = putProxy( in, 3 );
		inCount += putProxy( in + inCount, c % 2 ? 3 : 5 );
		b3Transform xf = { b3MulSV( 3.0f, randomVector() ), c % 8 == 5 ? b3Quat_identity : randomQuat() };
		float angle = c % 8 == 5 ? 0.0f : c % 3 ? 0.2f : 2.5f;
		inCount += putSweep( in + inCount, b3Transform_identity, b3Vec3_zero, randomVector(), angle );
		inCount += putSweep( in + inCount, xf, b3Vec3_zero, randomVector(), angle );
		int count = 1 + c % 5 / 2;
		in[inCount] = (float)count;
		for ( int side = 0; side < 2; ++side )
		{
			// The edges or the faces of a box, then the same vertex twice.
			int sets[6][3] = { { 0, 1, 2 }, { 4, 6, 5 }, { 1, 1, 3 }, { 2, 6, 2 }, { 7, 3, 3 }, { 5, 4, 1 } };
			int set = ( c / 5 + 5 * side ) % 6;
			if ( count == 3 && side == 1 && set < 2 && c % 4 == 0 )
			{
				set = 4;
			}
			for ( int i = 0; i < 3; ++i )
			{
				in[inCount + 1 + 3 * side + i] = (float)sets[set][i];
			}
		}
		inCount += 7;
		inCount += put3( in + inCount, randomUnit() );
		in[inCount++] = randomRange( 0.0f, 1.0f );
		outCount = separation( out, in );
	} );

	CASES( "findIncidentFace", 200, "", {
		// Grid normals tie the edges and the faces.
		inCount = put3( in, c % 2 ? randomUnit() : b3Normalize( gridPoint() ) );
		int count = putCloud( in + 3, c );
		b3HullData* hull = createCloudHull( in + 3, count );
		inCount += count;
		if ( hull != NULL )
		{
			outCount = hull->vertexCount;
			for ( int i = 0; i < outCount; ++i )
			{
				out[i] = (float)b3FindIncidentFace( hull, get3( in ), i );
			}
		}
	} );
	CASES( "clipPolygon", 300, "", {
		// Some planes go through the vertices of a polygon on the grid.
		int count = 3 + c % 9;
		float size = c % 3 ? 2.0f : 3.0f;
		for ( int i = 0; i < 4; ++i )
		{
			b3Vec3 normal = { randomRange( -1, 1 ), i == 0 ? 1.0f : 0.0f, randomRange( -1, 1 ) };
			b3Vec3 axes[4] = { { 1, 0, 0 }, { 0, 0, 1 }, { -1, 0, 0 }, { 0, 0, -1 } };
			bool grid = c % 3 == 0 && i > 0;
			inCount += putPlane( in + inCount, (b3Plane){ grid ? axes[randomBits() >> 30] : b3Normalize( normal ),
														  grid ? (float)( randomBits() >> 31 ) : randomRange( -0.2f, 1.5f ) } );
		}
		in[inCount++] = (float)count;
		for ( int i = 0; i < count; ++i )
		{
			b3CosSin cs = b3ComputeCosSin( 6.2831853f * (float)i / (float)count );
			b3Vec3 p = { size * cs.cosine, randomRange( -0.1f, 0.1f ), size * cs.sine };
			if ( c % 3 == 0 )
			{
				p.x = (float)(int)p.x;
				p.z = (float)(int)p.z;
			}
			inCount += put3( in + inCount, p );
		}
		outCount = clipPolygon( out, in );
	} );

	CASES( "collideSpheres", 100, "", {
		inCount = putSphere( in, c );
		inCount += putSphere( in + 4, c / 4 );
		b3Sphere a = getSphere( in );
		b3Sphere b = getSphere( in + 4 );
		// The first case has both centers at the same place.
		b3Transform t = c == 0 ? b3Transform_identity : placeConvex( &a.center, 1, &b.center, 1, a.radius + b.radius, c );
		inCount += put7( in + inCount, t );
		b3LocalManifoldPoint points[4] = { 0 };
		b3LocalManifold m = { .points = points };
		b3CollideSpheres( &m, 4, &a, &b, t );
		outCount = putManifold( out, &m );
	} );
	CASES( "collideCapsuleAndSphere", 100, "", {
		inCount = putCapsule( in, c );
		inCount += putSphere( in + 7, c );
		b3Capsule a = getCapsule( in );
		b3Sphere b = getSphere( in + 7 );
		b3Transform t = c == 0 ? b3Transform_identity : placeConvex( &a.center1, 2, &b.center, 1, a.radius + b.radius, c );
		inCount += put7( in + inCount, t );
		b3LocalManifoldPoint points[4] = { 0 };
		b3LocalManifold m = { .points = points };
		b3CollideCapsuleAndSphere( &m, 4, &a, &b, t );
		outCount = putManifold( out, &m );
	} );
	CASES( "collideCapsules", 300, "", {
		inCount = putCapsule( in, c );
		inCount += putCapsule( in + 7, c / 3 );
		b3Capsule a = getCapsule( in );
		b3Capsule b = getCapsule( in + 7 );
		b3Transform t = c == 0 ? b3Transform_identity : placeConvex( &a.center1, 2, &b.center1, 2, a.radius + b.radius, c );
		inCount += put7( in + inCount, t );
		b3LocalManifoldPoint points[4] = { 0 };
		b3LocalManifold m = { .points = points };
		b3CollideCapsules( &m, 4, &a, &b, t );
		outCount = putManifold( out, &m );
	} );
	CASES( "collideHullAndSphere", 150, "", {
		inCount = putConvex( in, c );
		int k = 0;
		b3HullData* a = getConvex( in, &k );
		inCount += putSphere( in + k, c );
		b3Sphere b = getSphere( in + k );
		// The center of some spheres is at the same distance to two faces.
		b3Transform t = c % 12 == 0 ? b3Transform_identity
									: placeConvex( b3GetHullPoints( a ), a->vertexCount, &b.center, 1, b.radius, c );
		inCount += putMotion( in + inCount, t, 3 );
		b3SimplexCache cache = { 0 };
		outCount = 0;
		for ( int i = 0; i < 3; ++i )
		{
			b3LocalManifoldPoint points[4] = { 0 };
			b3LocalManifold m = { .points = points };
			b3CollideHullAndSphere( &m, 4, a, &b, get7( in + k + 4 + 7 * i ), &cache );
			outCount += putManifold( out + outCount, &m );
			out[outCount++] = (float)cache.count;
		}
	} );
	CASES( "collideHullAndCapsule", 600, "", {
		inCount = putConvex( in, c / 4 );
		int k = 0;
		b3HullData* a = getConvex( in, &k );
		inCount += putCapsule( in + k, c );
		b3Capsule b = getCapsule( in + k );
		// Half of the segments start inside the hull.
		float radius = c % 8 < 4 ? b.radius : 0.0f;
		b3Transform t = placeConvex( b3GetHullPoints( a ), a->vertexCount, &b.center1, 2, radius, c );
		if ( c == 1 )
		{
			// The ends of the segment are over the edges of the face.
			inCount = k + 7;
			b = (b3Capsule){ { -in[1], 0.0f, 0.0f }, { in[1], 0.0f, 0.0f }, 0.25f };
			put3( in + k, b.center1 );
			put3( in + k + 3, b.center2 );
			in[k + 6] = b.radius;
			t = (b3Transform){ { 0.0f, in[2] + 0.2f, 0.0f }, b3Quat_identity };
		}
		inCount += putMotion( in + inCount, t, 3 );
		b3SimplexCache cache = { 0 };
		outCount = 0;
		for ( int i = 0; i < 3; ++i )
		{
			b3LocalManifoldPoint points[4] = { 0 };
			b3LocalManifold m = { .points = points };
			b3CollideHullAndCapsule( &m, 4, a, &b, get7( in + k + 7 + 7 * i ), &cache );
			outCount += putManifold( out + outCount, &m );
			out[outCount++] = (float)cache.count;
		}
	} );
	CASES( "separatingAxis", 300, "", {
		inCount = putConvex( in, c );
		inCount += putConvex( in + inCount, c / 6 );
		int k = 0;
		b3HullData* a = getConvex( in, &k );
		b3HullData* b = getConvex( in, &k );
		b3Transform t = placeConvex( b3GetHullPoints( a ), a->vertexCount, b3GetHullPoints( b ), b->vertexCount, 0.0f, c / 3 );
		inCount += put7( in + inCount, t );
		outCount = 0;
		for ( int i = 0; i < 2; ++i )
		{
			b3AxisQuery q = b3ComputeSeparatingAxis( a, b, t, i == 1 );
			outCount += putAxis( out + outCount, q.faceA );
			outCount += putAxis( out + outCount, q.faceB );
			outCount += putAxis( out + outCount, q.edge );
			out[outCount++] = (float)q.separatedFeature;
		}
	} );
	CASES( "collideHulls", 900, "", {
		inCount = putConvex( in, c );
		inCount += putConvex( in + inCount, c / 6 );
		int k = 0;
		b3HullData* a = getConvex( in, &k );
		b3HullData* b = getConvex( in, &k );
		in[inCount++] = c % 10 < 7 ? 0.0f : (float)( b3_manualFaceAxisA + c % 10 - 7 );
		b3Transform t = placeConvex( b3GetHullPoints( a ), a->vertexCount, b3GetHullPoints( b ), b->vertexCount, 0.0f, c / 3 );
		inCount += putMotion( in + inCount, t, 4 );
		outCount = collideHulls( out, in );
	} );

	CASES( "collideTriangleAndSphere", 200, "", {
		b3Vec3 triangle[3];
		makeTriangle( triangle, c );
		inCount = putSphere( in, c );
		b3Sphere b = getSphere( in );
		b3Transform t = placeConvex( triangle, 3, &b.center, 1, b.radius, c );
		if ( c == 0 )
		{
			// The center is on the triangle.
			t = (b3Transform){ b3MulSV( 0.5f, b3Add( triangle[0], triangle[2] ) ), b3Quat_identity };
		}
		inCount += putTriangles( in + inCount, triangle, t, 1 );
		for ( int i = 0; i < 3; ++i )
		{
			triangle[i] = get3( in + 4 + 3 * i );
		}
		b3LocalManifoldPoint points[4] = { 0 };
		b3LocalManifold m = { .points = points };
		b3CollideTriangleAndSphere( &m, 4, triangle, &b );
		outCount = putTriangleManifold( out, &m );
	} );
	CASES( "collideTriangleAndCapsule", 900, "", {
		b3Vec3 triangle[3];
		makeTriangle( triangle, c / 3 );
		inCount = putCapsule( in, c );
		b3Capsule b = getCapsule( in );
		// Some segments start through the triangle.
		float radius = c % 8 < 4 ? b.radius : 0.0f;
		b3Transform t = placeConvex( triangle, 3, &b.center1, 2, radius, c / 2 );
		if ( c % 7 == 0 )
		{
			t = (b3Transform){ { randomRange( -1, 1 ), randomRange( 0.0f, 0.2f ), randomRange( -1, 0.5f ) }, randomQuat() };
		}
		if ( c == 1 )
		{
			// Both ends are over the edges of the triangle.
			b = (b3Capsule){ { -0.5f, 0.0f, 0.0f }, { 0.5f, 0.0f, 0.0f }, 0.25f };
			put3( in, b.center1 );
			put3( in + 3, b.center2 );
			in[6] = b.radius;
			t = (b3Transform){ { -0.5f, 0.2f, 0.0f }, b3Quat_identity };
		}
		inCount += putTriangles( in + inCount, triangle, t, 3 );
		b3SimplexCache cache = { 0 };
		outCount = 0;
		for ( int i = 0; i < 3; ++i )
		{
			for ( int j = 0; j < 3; ++j )
			{
				triangle[j] = get3( in + 7 + 9 * i + 3 * j );
			}
			b3LocalManifoldPoint points[4] = { 0 };
			b3LocalManifold m = { .points = points };
			b3CollideTriangleAndCapsule( &m, 4, triangle, &b, &cache );
			outCount += putTriangleManifold( out + outCount, &m );
			out[outCount++] = (float)cache.count;
		}
	} );
	CASES( "collideTriangleAndHull", 1200, "", {
		b3Vec3 triangle[3];
		makeTriangle( triangle, c / 6 );
		inCount = putConvex( in, c );
		int k = 0;
		b3HullData* b = getConvex( in, &k );
		int manual = c % 10 < 7 ? 0 : b3_manualFaceAxisA + c % 10 - 7;
		bool speculative = c % 4 != 1;
		in[inCount++] = (float)manual;
		in[inCount++] = (float)speculative;
		b3Transform t = placeConvex( triangle, 3, b3GetHullPoints( b ), b->vertexCount, 0.0f, c / 3 );
		inCount += putTriangles( in + inCount, triangle, t, 4 );
		b3SATCache cache = { 0 };
		outCount = 0;
		for ( int i = 0; i < 4; ++i )
		{
			for ( int j = 0; j < 3; ++j )
			{
				triangle[j] = get3( in + k + 2 + 9 * i + 3 * j );
			}
			if ( manual != 0 )
			{
				cache = (b3SATCache){ .type = (uint8_t)manual };
			}
			b3LocalManifoldPoint points[64] = { 0 };
			b3LocalManifold m = { .points = points };
			b3CollideTriangleAndHull( &m, 64, triangle[0], triangle[1], triangle[2], b, &cache, speculative );
			outCount += putTriangleManifold( out + outCount, &m );
			out[outCount++] = cache.separation;
			out[outCount++] = (float)cache.type;
			out[outCount++] = (float)cache.indexA;
			out[outCount++] = (float)cache.indexB;
			// The reference also counts a manual axis as a hit.
			out[outCount++] = manual != 0 ? 0.0f : (float)cache.hit;
		}
	} );

	CASES( "pairSet", 24, "", {
		inCount = c == 0 ? 3 : 240;
		int range = 4 + 2 * c;
		for ( int i = 0; i < inCount; i += 3 )
		{
			in[i] = (float)( ( randomBits() >> 8 ) % ( c % 2 ? 8 : 10 ) );
			int a = (int)( ( randomBits() >> 8 ) % range );
			in[i + 1] = (float)a;
			in[i + 2] = (float)( ( a + 1 + ( randomBits() >> 8 ) % ( range - 1 ) ) % range );
		}
		outCount = pairSet( out, in, inCount );
	} );
	CASES( "contactLinks", 120, "", {
		inCount = ( 60 + 2 * c ) & ~1;
		inCount = inCount > 256 ? 256 : inCount;
		for ( int i = 0; i < inCount; i += 2 )
		{
			in[i] = (float)( i < 16 ? 0 : ( randomBits() >> 8 ) % 20 );
			in[i + 1] = (float)( ( randomBits() >> 8 ) % 100000 );
		}
		outCount = contactLinks( out, in, inCount );
	} );
	CASES( "updateContact", 360, "", {
		static const int kinds[6][2] = { { 0, 0 }, { 1, 0 }, { 1, 1 }, { 2, 0 }, { 2, 1 }, { 2, 2 } };
		Geometry g[2];
		int k1 = 0;
		in[inCount++] = (float)( ( c / 6 ) % 32 );
		for ( int i = 0; i < 2; ++i )
		{
			inCount += putGeometry( in + inCount, kinds[c % 6][i], i == 0 ? c / 6 : c / 36 );
			int k = i == 0 ? 1 : k1;
			g[i] = getGeometry( in, &k );
			in[inCount++] = randomRange( 0.0f, 1.0f );
			in[inCount++] = randomRange( 0.0f, 1.0f );
			in[inCount++] = ( c / 6 + i ) % 3 == 0 ? randomRange( 0.0f, 0.5f ) : 0.0f;
			inCount += put3( in + inCount, c % 5 ? b3Vec3_zero : randomVector() );
			k1 = inCount;
		}
		inCount += put7( in + inCount, c < 12 ? b3Transform_identity : (b3Transform){ randomVector(), randomQuat() } );
		int countA;
		int countB;
		float radiusA;
		float radiusB;
		const b3Vec3* pointsA = geometryPoints( g + 0, &countA, &radiusA );
		const b3Vec3* pointsB = geometryPoints( g + 1, &countB, &radiusB );
		b3Transform t = c == 0 ? b3Transform_identity : placeConvex( pointsA, countA, pointsB, countB, radiusA + radiusB, c / 6 );
		inCount += putMotion( in + inCount, t, 4 );
		inCount += put3( in + inCount, b3MulSV( 0.01f, randomUnit() ) );
		inCount += put4( in + inCount, b3MakeQuatFromAxisAngle( randomUnit(), 0.02f ) );
		outCount = updateContact( out, in );
	} );

	CASES( "dynamicTree", 60, "", {
		inCount = 256 - 2 * ( c % 60 );
		for ( int i = 0; i < inCount; i += 2 )
		{
			in[i] = (float)( i < 2 * ( c % 20 ) ? 0 : ( randomBits() >> 8 ) % 32 );
			in[i + 1] = (float)( ( randomBits() >> 8 ) % 8000000 );
		}
		outCount = dynamicTree( out, in, inCount );
	} );
	CASES( "broadPhase", 60, "", {
		inCount = 255;
		in[0] = (float)( c % 4 == 3 );
		for ( int i = 1; i < inCount; i += 2 )
		{
			in[i] = (float)( i < 40 ? 0 : ( randomBits() >> 8 ) % 19 );
			in[i + 1] = (float)( ( randomBits() >> 8 ) % 1000000 );
		}
		outCount = broadPhase( out, in, inCount );
	} );
	CASES( "islands", 60, "", {
		inCount = 255;
		in[0] = (float)( c % 4 == 3 ? 1 + c / 4 % 2 : 0 );
		for ( int i = 1; i < inCount; i += 2 )
		{
			in[i] = (float)( i < ( in[0] != 0.0f ? 90 : 40 ) ? 0 : ( randomBits() >> 8 ) % 20 );
			in[i + 1] = (float)( ( randomBits() >> 8 ) % 1000000 );
		}
		outCount = islands( out, in, inCount );
	} );
	CASES( "contactSteps", 64, "", {
		// The output has room for 56 steps.
		inCount = 181;
		in[0] = (float)( c % 4 == 2 ? 1 : c % 8 == 3 ? 2 : 0 );
		in[1] = (float)( c % 4 ? ( randomBits() >> 8 ) % 1000000 : 1 + 60 * c );
		in[2] = (float)( 1 + c % 5 );
		for ( int i = 3; i < inCount; i += 2 )
		{
			in[i] = (float)( i < ( in[0] != 0.0f ? 100 : 50 ) ? 0 : ( randomBits() >> 8 ) % 20 );
			in[i + 1] = (float)( ( randomBits() >> 8 ) % 1000000 );
		}
		outCount = contactSteps( out, in, inCount );
	} );
	CASES( "continuousSteps", 64, "", {
		inCount = 181;
		in[0] = (float)( c % 4 == 2 ? 4 : c % 8 == 3 ? 5 : 3 );
		in[1] = (float)( c % 4 ? ( randomBits() >> 8 ) % 1000000 : 1 + 60 * c );
		in[2] = (float)( 1 + c % 5 );
		for ( int i = 3; i < inCount; i += 2 )
		{
			in[i] = (float)( i < ( in[0] != 3.0f ? 100 : 50 ) ? 0 : ( randomBits() >> 8 ) % 20 );
			in[i + 1] = (float)( ( randomBits() >> 8 ) % 1000000 );
		}
		outCount = contactSteps( out, in, inCount );
	} );
	CASES( "jointSteps", 200, "", {
		inCount = 252;
		in[0] = (float)( c % 3 );
		in[1] = (float)( ( randomBits() >> 8 ) % 1000000 );
		in[2] = (float)( 1 + c % 5 );
		for ( int i = 3; i < inCount; i += 3 )
		{
			// Fewer bodies get more joints each. The output has room for 42 steps.
			int bodyEnd = in[0] == 1.0f ? 93 : 45, jointEnd = in[0] == 1.0f ? 165 : 93;
			in[i] = (float)( i < bodyEnd ? 0 : i < jointEnd ? 1 : ( randomBits() >> 8 ) % 24 );
			in[i] = in[i] > 21.0f ? 1.0f : in[i];
			in[i + 1] = (float)( ( randomBits() >> 8 ) % 8000000 );
			in[i + 2] = (float)( ( randomBits() >> 8 ) % 8000000 );
		}
		outCount = jointSteps( out, in, inCount );
	} );
	CASES( "worldQueries", 200, "", {
		inCount = 248;
		for ( int i = 0; i < inCount; i += 8 )
		{
			in[i] = (float)( i < 80 ? 0 : 1 + ( randomBits() >> 8 ) % 17 );
			in[i + 1] = (float)( ( randomBits() >> 8 ) % 8000000 );
			put3( in + i + 2, (b3Vec3){ randomRange( -2, 2 ), randomRange( -2, 2 ), randomRange( -2, 2 ) } );
			bool still = ( randomBits() >> 8 ) % 16 == 0;
			put3( in + i + 5, still ? b3Vec3_zero
									: (b3Vec3){ randomRange( -4, 4 ), randomRange( -4, 4 ), randomRange( -4, 4 ) } );
		}
		outCount = worldQueries( out, in, inCount );
	} );
	CASES( "sensorSteps", 200, "", {
		inCount = 121;
		in[0] = (float)( ( randomBits() >> 8 ) % 1000000 );
		for ( int i = 1; i < inCount; i += 2 )
		{
			in[i] = (float)( i < 41 ? 0 : 1 + ( randomBits() >> 8 ) % 18 );
			in[i + 1] = (float)( ( randomBits() >> 8 ) % 8000000 );
		}
		outCount = sensorSteps( out, in, inCount );
	} );

	// The inputs: the kind of surface, its normal, its offset, the size.
	CASES( "submerged", 1500, "", {
		inCount = 11;
		in[0] = (float)( ( randomBits() >> 8 ) % 6 );
		for ( int i = 1; i < inCount; ++i )
		{
			in[i] = 2.0f * (float)( ( randomBits() >> 8 ) % 1000001 ) * 1.0e-6f - 1.0f;
		}
		b3Vec3 axis = in[0] == 5.0f ? b3Vec3_zero : (b3Vec3){ in[5], in[6], in[7] };
		b3Sphere sphere = { axis, 0.5f + 0.5f * in[8] };
		b3Capsule capsule = { b3MulSV( -1.0f, axis ), axis, 0.1f + b3AbsFloat( in[9] ) };
		b3BoxHull box = b3MakeBoxHull( 0.1f + b3AbsFloat( in[8] ), 0.1f + b3AbsFloat( in[9] ), 0.1f + b3AbsFloat( in[10] ) );
		outCount = putSubmerged( out, b3ComputeSubmergedSphere( &sphere, pickSurface( in, axis, 2.0f ) ) );
		outCount += putSubmerged( out + outCount, b3ComputeSubmergedCapsule( &capsule, pickSurface( in, axis, 2.0f ) ) );
		outCount += putSubmerged( out + outCount, b3ComputeSubmergedHull( &box.base, pickSurface( in, axis, 1.0f ) ) );
	} );
	CASES( "surfaceSteps", 200, "", {
		inCount = 241;
		in[0] = (float)( ( randomBits() >> 8 ) % 1000000 );
		for ( int i = 1; i < inCount; i += 3 )
		{
			in[i] = (float)( i < 49 ? 0 : 1 + ( randomBits() >> 8 ) % 25 );
			in[i + 1] = (float)( ( randomBits() >> 8 ) % 8000000 );
			in[i + 2] = (float)( ( randomBits() >> 8 ) % 8000000 );
		}
		outCount = surfaceSteps( out, in, inCount, plainGround );
	} );
	CASES( "createMesh", 1500, "", {
		inCount = fillTraceMesh( in );
		b3MeshData* mesh = createTraceMesh( in, inCount );
		outCount = putMesh( out, mesh );
		if ( mesh != NULL )
		{
			b3DestroyMesh( mesh );
		}
	} );
	CASES( "queryMesh", 2500, "", {
		int scaleKind = (int)( randomBits() >> 8 ) % 4;
		float scale = randomRange( 0.5f, 2.0f );
		for ( int i = 0; i < 3; ++i )
		{
			in[i] = scaleKind == 0 ? 1.0f : scaleKind == 1 ? scale : randomRange( 0.5f, 2.0f );
			in[i] = scaleKind != 0 && randomBits() >> 30 == 0 ? -in[i] : in[i];
		}
		in[3] = (float)( ( randomBits() >> 8 ) % 100000 );
		for ( int i = 4; i < 13; ++i )
		{
			in[i] = randomRange( i < 10 ? -2.5f : -6.0f, i < 10 ? 2.5f : 6.0f );
		}
		if ( randomBits() >> 31 )
		{
			in[10 + (int)in[3] % 3] = 0.0f;
		}
		b3Transform t = { { randomRange( -2.0f, 2.0f ), randomRange( -2.0f, 2.0f ), randomRange( -2.0f, 2.0f ) }, randomQuat() };
		memcpy( in + 13, &t, sizeof( t ) );
		in[20] = (int)in[3] % 5 == 0 ? 0.0f : randomRange( 0.05f, 1.0f );
		in[21] = (int)in[3] % 7 == 0 ? 0.4f : 1.0f;
		inCount = 24 + fillTraceMesh( in + 24 );
		outCount = queryTraceMesh( out, in, inCount );
	} );
	CASES( "collideMesh", 1500, "", {
		inCount = fillCollideMesh( in, c );
		outCount = collideTraceMesh( out, in, inCount );
	} );
	CASES( "meshSteps", 100, "", {
		inCount = 241;
		in[0] = (float)( ( randomBits() >> 8 ) % 1000000 );
		for ( int i = 1; i < inCount; i += 3 )
		{
			in[i] = (float)( i < 55 ? 0 : 1 + ( randomBits() >> 8 ) % 28 );
			in[i + 1] = (float)( ( randomBits() >> 8 ) % 8000000 );
			in[i + 2] = (float)( ( randomBits() >> 8 ) % 8000000 );
		}
		outCount = surfaceSteps( out, in, inCount, meshGround );
	} );
	CASES( "queryHeightField", 3000, "", {
		inCount = fillHeightField( in, c );
		outCount = queryTraceHeightField( out, in );
	} );
	CASES( "heightFieldSteps", 120, "", {
		inCount = 241;
		in[0] = (float)( ( randomBits() >> 8 ) % 1000000 );
		for ( int i = 1; i < inCount; i += 3 )
		{
			in[i] = (float)( i < 55 ? 0 : 1 + ( randomBits() >> 8 ) % 28 );
			in[i + 1] = (float)( ( randomBits() >> 8 ) % 8000000 );
			in[i + 2] = (float)( ( randomBits() >> 8 ) % 8000000 );
		}
		outCount = surfaceSteps( out, in, inCount, terrainGround );
	} );
	CASES( "queryCompound", 2000, "", {
		inCount = 15;
		in[0] = (float)( ( randomBits() >> 8 ) % 1000000 );
		for ( int i = 1; i < 7; ++i )
		{
			in[i] = randomRange( -4.0f, 4.0f );
		}
		b3Transform t = { { randomRange( -2.0f, 2.0f ), randomRange( -1.0f, 1.0f ), randomRange( -2.0f, 2.0f ) }, randomQuat() };
		memcpy( in + 7, &t, sizeof( t ) );
		in[14] = randomRange( 0.0f, 0.8f );
		outCount = queryTraceCompound( out, in );
	} );
	CASES( "compoundSteps", 120, "", {
		inCount = 241;
		in[0] = (float)( ( randomBits() >> 8 ) % 1000000 );
		for ( int i = 1; i < inCount; i += 3 )
		{
			in[i] = (float)( i < 55 ? 0 : 1 + ( randomBits() >> 8 ) % 28 );
			in[i + 1] = (float)( ( randomBits() >> 8 ) % 8000000 );
			in[i + 2] = (float)( ( randomBits() >> 8 ) % 8000000 );
		}
		outCount = surfaceSteps( out, in, inCount, compoundGround );
	} );
	draws = true;
	CASES( "drawSteps", 60, "", {
		inCount = 241;
		in[0] = (float)( ( randomBits() >> 8 ) % 1000000 );
		for ( int i = 1; i < inCount; i += 3 )
		{
			in[i] = (float)( i < 55 ? 0 : 1 + ( randomBits() >> 8 ) % 28 );
			in[i + 1] = (float)( ( randomBits() >> 8 ) % 8000000 );
			in[i + 2] = (float)( ( randomBits() >> 8 ) % 8000000 );
		}
		outCount = surfaceSteps( out, in, inCount, meshGround );
	} );
	CASES( "drawJoints", 60, "", {
		inCount = 222;
		in[0] = (float)( c % 3 );
		in[1] = (float)( ( randomBits() >> 8 ) % 1000000 );
		in[2] = (float)( 1 + c % 5 );
		for ( int i = 3; i < inCount; i += 3 )
		{
			in[i] = (float)( i < 48 ? 0 : i < 120 ? 1 : ( randomBits() >> 8 ) % 22 );
			in[i + 1] = (float)( ( randomBits() >> 8 ) % 8000000 );
			in[i + 2] = (float)( ( randomBits() >> 8 ) % 8000000 );
		}
		outCount = jointSteps( out, in, inCount );
	} );
	draws = false;
	return 0;
}
