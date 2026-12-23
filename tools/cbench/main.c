// Runs one benchmark scene of the Box3D reference and prints one line:
//
//   <milliseconds> <checksum> <bodies> <SIMD width>
//
// samples/cmd/compare starts it. Usage: cbench <scene> <workers> <steps>

#include "benchmarks.h"
#include "sat_benchmark.h"

#include "box3d/box3d.h"

#include "body.h"
#include "physics_world.h"

#include <inttypes.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

typedef struct Scene
{
	const char* name;
	void ( *capacity )( b3Capacity* );
	void ( *create )( b3WorldId );
	void ( *step )( b3WorldId, int );
} Scene;

// The same functions as the benchmark application of Box3D.
static const Scene scenes[] = {
	{ "large_pyramid", NULL, CreateLargePyramid, NULL },
	{ "many_pyramids", NULL, CreateManyPyramids, NULL },
	{ "joint_grid", NULL, CreateJointGrid, NULL },
	{ "rain", GetRainCapacity, CreateRain, StepRain },
	{ "convex_pile", GetConvexPileCapacity, CreateConvexPile, NULL },
	{ "washer", GetWasherCapacity, CreateWasher, NULL },
	{ "mesh_drop", NULL, CreateMeshDropBenchmark, NULL },
};

static uint64_t mix( uint64_t hash, const float* values, int count )
{
	for ( int i = 0; i < count; ++i )
	{
		uint32_t bits;
		memcpy( &bits, values + i, sizeof( bits ) );
		hash = ( hash ^ bits ) * 1099511628211ull;
	}
	return hash;
}

// The same hash as Checksum of the port.
static uint64_t checksum( b3WorldId worldId )
{
	b3World* world = b3GetWorldFromId( worldId );
	uint64_t hash = 14695981039346656037ull;
	for ( int i = 0; i < world->bodies.count; ++i )
	{
		b3Body* body = world->bodies.data + i;
		if ( body->id == B3_NULL_INDEX )
		{
			continue;
		}
		b3WorldTransform t = b3GetBodySim( world, body )->transform;
		float pose[] = { t.p.x, t.p.y, t.p.z, t.q.v.x, t.q.v.y, t.q.v.z, t.q.s };
		hash = mix( hash, pose, 7 );
		b3BodyState* state = b3GetBodyState( world, body );
		if ( state != NULL )
		{
			b3Vec3 v = state->linearVelocity, w = state->angularVelocity;
			float velocity[] = { v.x, v.y, v.z, w.x, w.y, w.z };
			hash = mix( hash, velocity, 6 );
		}
	}
	return hash;
}

int main( int argc, char** argv )
{
	const Scene* scene = NULL;
	for ( size_t i = 0; argc == 4 && i < sizeof( scenes ) / sizeof( scenes[0] ); ++i )
	{
		if ( strcmp( scenes[i].name, argv[1] ) == 0 )
		{
			scene = scenes + i;
		}
	}
	if ( scene == NULL )
	{
		fprintf( stderr, "usage: cbench <scene> <workers> <steps>\n" );
		return 2;
	}
	int stepCount = atoi( argv[3] );

	b3WorldDef def = b3DefaultWorldDef();
	def.workerCount = atoi( argv[2] );
	if ( scene->capacity != NULL )
	{
		scene->capacity( &def.capacity );
	}
	b3WorldId world = b3CreateWorld( &def );
	scene->create( world );

	// The first step makes all the contacts. The clock starts after it, as in
	// the benchmark application of Box3D.
	uint64_t start = 0;
	for ( int i = 0; i < stepCount; ++i )
	{
		if ( scene->step != NULL )
		{
			scene->step( world, i );
		}
		b3World_Step( world, 1.0f / 60.0f, 4 );
		if ( i == 0 )
		{
			start = b3GetTicks();
		}
	}
	float milliseconds = b3GetMilliseconds( start );

	printf( "%.3f %016" PRIx64 " %d %d\n", milliseconds, checksum( world ), b3World_GetCounters( world ).bodyCount,
			GetSimdWidth() );
	return 0;
}
