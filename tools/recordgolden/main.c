// Writes the records that the Box3D reference makes for one scene.
#include "box3d/box3d.h"

#include <stdio.h>

static bool overlap( b3ShapeId shapeId, void* context )
{
	(void)shapeId, (void)context;
	return true;
}

static float cast( b3ShapeId shapeId, b3Pos point, b3Vec3 normal, float fraction, uint64_t userMaterialId, int triangleIndex,
				   int childIndex, void* context )
{
	(void)shapeId, (void)point, (void)normal, (void)userMaterialId, (void)triangleIndex, (void)childIndex, (void)context;
	return fraction;
}

static bool planes( b3ShapeId shapeId, const b3PlaneResult* plane, int planeCount, void* context )
{
	(void)shapeId, (void)plane, (void)planeCount, (void)context;
	return true;
}

int main( int argc, char** argv )
{
	if ( argc != 2 )
	{
		fprintf( stderr, "usage: recordgolden <output>\n" );
		return 1;
	}

	b3WorldDef worldDef = b3DefaultWorldDef();
	b3WorldId world = b3CreateWorld( &worldDef );
	b3Recording* recording = b3CreateRecording( 0 );
	b3World_StartRecording( world, recording );

	// The header and the snapshot come before the first state hash.
	int begin = b3Recording_GetSize( recording ) - ( 4 + 4 + 8 );

#include "scene.inl"

	// The bounds and the end of the world come before the geometry.
	int end = b3Recording_GetSize( recording ) + ( 4 + 24 ) + ( 4 + 4 );
	b3World_StopRecording( world );

	FILE* file = fopen( argv[1], "wb" );
	if ( file == NULL )
	{
		return 1;
	}
	fwrite( b3Recording_GetData( recording ) + begin, 1, (size_t)( end - begin ), file );
	return fclose( file );
}
