#ifdef WIN32
#include <Windows.h>
#include <conio.h>
#else
#include <unistd.h>
#include <sys/time.h>
#include <time.h>
#include <fcntl.h>
#include <termios.h>
#endif
#include <stdio.h>
#include <stdlib.h>
#include <stdint.h>
#include <stdbool.h>
#include <string.h>
#include <signal.h>
#include "system/system.h"
#include "math/math.h"
#include "physics/physics.h"
#include "utils/bvh.h"
#include "utils/entitylist.h"
#include "camera/camera.h"
#include "network/net_entity.h"
#include "network/net_game.h"
#include "network/net_host.h"
#include "network/net_replication.h"
#include "network/network.h"
#include "asteroids.h"

#define SERVER_PORT				4545
#define SERVER_PHYSICS_DT		PHYSICS_TIMESTEP
#define SERVER_NETWORK_RATE		60.0
#define SERVER_NETWORK_DT		(1.0/SERVER_NETWORK_RATE)
#define SERVER_MAX_PHYSICS_STEPS	8

MemZone_t *zone=NULL;
EntityList_t    entityList;
BVH_t           bvh;

static RigidBody_t playerBodies[NETHOST_MAX_PEERS];
static uint32_t playerIDs[NETHOST_MAX_PEERS];
static uint32_t playerSequence[NETHOST_MAX_PEERS];

// Collision response owed to each player's client
static struct
{
	bool pending;
	vec3 velocity, angularVelocity;
	uint32_t sent;
} playerImpulse[NETHOST_MAX_PEERS];

#define MAX_EMITTERS 1000
 
typedef struct
{
    RigidBody_t body;
    uint32_t entityID;
    float life;
} PhyParticleEmitter_t;
 
static PhyParticleEmitter_t emitters[MAX_EMITTERS];
 
#define MAX_MANIFOLDS 10000

static struct
{
    Entity_t *objA, *objB;
    CollisionManifold_t manifold;
} manifoldList[MAX_MANIFOLDS];

static uint32_t numManifolds=0;
static bool     running=true;

#ifdef WIN32
double GetClock(void)
{
	static uint64_t frequency=0;
	uint64_t count;

	if(!frequency)
		QueryPerformanceFrequency((LARGE_INTEGER *)&frequency);

	QueryPerformanceCounter((LARGE_INTEGER *)&count);

	return (double)count/frequency;
}
#else
double GetClock(void)
{
    struct timespec ts;

    if(!clock_gettime(CLOCK_MONOTONIC, &ts))
        return ts.tv_sec+(double)ts.tv_nsec/1000000000.0;

    return 0.0;
}
#endif

static inline void SleepMS(uint32_t ms)
{
#ifdef WIN32
    Sleep(ms);
#else
    struct timespec ts={
        .tv_sec=ms/1000,
        .tv_nsec=(ms%1000)*1000000L,
    };
    nanosleep(&ts, NULL);
#endif
}

#ifndef WIN32
// kbhit for *nix
int _kbhit(void)
{
	struct termios oldt, newt;
	int ch;
	int oldf;

	tcgetattr(STDIN_FILENO, &oldt);
	newt=oldt;
	newt.c_lflag&=~(ICANON|ECHO);
	tcsetattr(STDIN_FILENO, TCSANOW, &newt);
	oldf=fcntl(STDIN_FILENO, F_GETFL, 0);
	fcntl(STDIN_FILENO, F_SETFL, oldf|O_NONBLOCK);

	ch=getchar();

	tcsetattr(STDIN_FILENO, TCSANOW, &oldt);
	fcntl(STDIN_FILENO, F_SETFL, oldf);

	if(ch!=EOF)
	{
		ungetc(ch, stdin);
		return 1;
	}

	return 0;
}
#endif

uint32_t AddServerEmitter(vec3 position, vec3 velocity, float life)
{
    for(uint32_t i=0;i<MAX_EMITTERS;i++)
    {
        if(emitters[i].life>0.0f||emitters[i].entityID!=UINT32_MAX)
            continue;
 
        emitters[i].body.position=position;
        emitters[i].body.velocity=velocity;
        emitters[i].life=life;
        emitters[i].entityID=EntityList_Add(&entityList, &emitters[i].body, true, 0, 0, 0, ENTITYOBJECTTYPE_PROJECTILE, NULL);
 
        return emitters[i].entityID;
    }
 
    DBGPRINTF(DEBUG_WARNING, "AddServerEmitter: emitter pool full\n");
    return UINT32_MAX;
}
 
static void RemoveServerEmitter(uint32_t index)
{
    if(index>=MAX_EMITTERS)
        return;
 
    if(emitters[index].entityID!=UINT32_MAX)
    {
        EntityList_Remove(&entityList, emitters[index].entityID);
        emitters[index].entityID=UINT32_MAX;
    }
 
    emitters[index].life=0.0f;
}

uint32_t AddPlayer(uint32_t clientID)
{
    if(clientID>=NETHOST_MAX_PEERS)
        return UINT32_MAX;

	// Same shape as the client's flight camera (see CameraInit)
	const float radius=3.0f;
	const float mass=(1.0f/6000.0f)*(1.33333333f*PI*radius);
	const float inertia=5.0f*mass*(radius*radius);

	playerBodies[clientID]=(RigidBody_t)
	{
		.orientation=Vec4(0.0f, 0.0f, 0.0f, 1.0f),
		.mass=mass, .invMass=1.0f/mass,
		.inertia=inertia, .invInertia=1.0f/inertia,
		.restitution=0.8f, .friction=0.1f,
		.type=RIGIDBODY_SPHERE, .radius=radius,
	};

	// Reusing modelID to track clientID
    uint32_t id=EntityList_Add(&entityList, &playerBodies[clientID], true, clientID, 0, 0, ENTITYOBJECTTYPE_PLAYER, NULL);

    DBGPRINTF(DEBUG_INFO, "Player %d added, entity ID %d\n", clientID, id);

    return id;
}

void RemovePlayer(uint32_t clientID, uint32_t entityID)
{
    if(clientID>=NETHOST_MAX_PEERS)
        return;

    if(entityID!=UINT32_MAX)
        EntityList_Remove(&entityList, entityID);

    playerImpulse[clientID].pending=false;

    memset(&playerBodies[clientID], 0, sizeof(playerBodies[clientID]));

    DBGPRINTF(DEBUG_INFO, "Player %d removed\n", clientID);
}

static void HandleSignal(int sig)
{
    (void)sig;
    DBGPRINTF(DEBUG_INFO, "\nServer shutting down...\n");
    running=false;
}

static void TestCollision(Entity_t *objA, Entity_t *objB)
{
    CollisionManifold_t manifold=PhysicsCollision(objA->body, objB->body);

    if(manifold.contactCount>0&&numManifolds<MAX_MANIFOLDS)
    {
        manifoldList[numManifolds].objA=objA;
        manifoldList[numManifolds].objB=objB;
        manifoldList[numManifolds].manifold=manifold;
        numManifolds++;
    }
}

// Record what a contact did to a body, if it belongs to a player
static void AddPlayerImpulse(const RigidBody_t *body, const RigidBody_t *before)
{
	for(uint32_t i=0;i<NETHOST_MAX_PEERS;i++)
	{
		if(body!=&playerBodies[i])
			continue;

		const vec3 velocity=Vec3_Subv(body->velocity, before->velocity);
		const vec3 angularVelocity=Vec3_Subv(body->angularVelocity, before->angularVelocity);

		if(Vec3_Dot(velocity, velocity)+Vec3_Dot(angularVelocity, angularVelocity)>0.0f)
		{
			playerImpulse[i].pending=true;
			playerImpulse[i].velocity=Vec3_Addv(playerImpulse[i].velocity, velocity);
			playerImpulse[i].angularVelocity=Vec3_Addv(playerImpulse[i].angularVelocity, angularVelocity);
		}
	}
}

static void SendPlayerImpulses(NetHost_t *server)
{
	for(uint32_t i=0;i<NETHOST_MAX_PEERS;i++)
	{
		if(!playerImpulse[i].pending)
			continue;

		NetGameImpulse_t message={ .type=NETGAME_IMPULSE };
		memcpy(message.velocity, &playerImpulse[i].velocity, sizeof(message.velocity));
		memcpy(message.angularVelocity, &playerImpulse[i].angularVelocity, sizeof(message.angularVelocity));

		// If the queue is full, keep it and try again next tick
		if(NetHost_Send(server, i, NET_RELIABLE, &message, sizeof(message)))
		{
			playerImpulse[i].pending=false;
			playerImpulse[i].velocity=Vec3b(0.0f);
			playerImpulse[i].angularVelocity=Vec3b(0.0f);
			playerImpulse[i].sent++;
		}
	}
}

static void PhysicsTick(float dt)
{
	for(uint32_t i=0;i<MAX_EMITTERS;i++)
	{
		if(emitters[i].entityID==UINT32_MAX)
			continue;  // slot not in use

		if(emitters[i].life>0.0f)
			emitters[i].life-=dt;
		else
			RemoveServerEmitter(i);
	}

	for(uint32_t i=0;i<entityList.entityCount;i++)
	{
        Entity_t *entity=&entityList.entities[i];

		// TODO: Should this be done anyway, even though the client updates the physics for it's player?
        if(entity->objectType!=ENTITYOBJECTTYPE_PLAYER)
            PhysicsIntegrate(entity->body, dt);
    }

    // Broadphase
    memset(manifoldList, 0, sizeof(manifoldList));
    numManifolds=0;

    EntityList_RecalculateBounds(&entityList);
    BVH_Build(&bvh, &entityList);
    BVH_Test(&bvh, &entityList, TestCollision);

    // Narrowphase and response
    for(uint32_t i=0;i<numManifolds;i++)
    {
        CollisionManifold_t *manifold=&manifoldList[i].manifold;
        Entity_t *objA=manifoldList[i].objA;
        Entity_t *objB=manifoldList[i].objB;

        for(uint32_t j=0;j<manifold->contactCount;j++)
        {
            const RigidBody_t beforeA=*manifold->a, beforeB=*manifold->b;
            float impactSpeed=PhysicsResolveCollision(manifold->a, manifold->b, manifold->contacts[j]);

            AddPlayerImpulse(manifold->a, &beforeA);
            AddPlayerImpulse(manifold->b, &beforeB);

            if(impactSpeed<2.0f)
				continue;

            // Asteroid-asteroid: physics response only, no special handling
            if(objA->objectType==ENTITYOBJECTTYPE_FIELD&&objB->objectType==ENTITYOBJECTTYPE_FIELD)
                continue;

            // Projectile hits asteroid - split
			// TODO: This feels dumb, should just do the split on server and just spawn the new asteroids
            // if((objA->objectType==ENTITYOBJECTTYPE_PROJECTILE&&objB->objectType==ENTITYOBJECTTYPE_FIELD)||
            //    (objB->objectType==ENTITYOBJECTTYPE_PROJECTILE&&objA->objectType==ENTITYOBJECTTYPE_FIELD))
            // {
            //     Entity_t *asteroid=(objA->objectType==ENTITYOBJECTTYPE_FIELD)?objA:objB;

            //     uint32_t rngSnapshot=GetRandomSeed();
            //     uint32_t asteroidIndex=UINT32_MAX;

            //     for(uint32_t k=0;k<numAsteroids;k++)
            //     {
            //         if(asteroid->body==&asteroids[k])
            //         {
            //             asteroidIndex=k;
            //             break;
            //         }
            //     }

            //     if(asteroidIndex==UINT32_MAX)
            //         continue;

            //     uint32_t parentID=asteroid->ID;

            //     SplitAsteroid(asteroidIndex, manifold->contacts[j], impactSpeed);

            //     NetEvent_t ev={ .type=NETEVENT_SPLIT, .split={ .parentID=parentID, .rngSnapshot=rngSnapshot, .contactPoint=manifold->contacts[j].position, .contactNormal=manifold->contacts[j].normal, .impactSpeed=impactSpeed } };
            //     ServerNetwork_BroadcastEvent(&ev);
            // }
        }
    }

    EntityList_Rebuild(&entityList);
}

// World setup
static void GenerateWorld(uint32_t seed)
{
    RandomSeed(seed);

    ResetAsteroids();

	EntityList_Clear(&entityList);
    for(uint32_t i=0;i<numAsteroids;i++)
    {
		// Reusing modelID to track asteroid variants
        EntityList_Add(&entityList, &asteroids[i], true, asteroidModels[i].variant, 0, 0, ENTITYOBJECTTYPE_FIELD, NULL);
    }

    DBGPRINTF(DEBUG_INFO, "World generated: %d asteroids, seed %u\n", numAsteroids, seed);
}

int main(int argc, char **argv)
{
    DBGPRINTF(DEBUG_INFO, "Allocating zone memory...\n");
    zone=Zone_Init(8*1000*1000);

    if(!zone)
    {
        DBGPRINTF(DEBUG_ERROR, "Failed to allocate zone memory.\n");
        return 1;
    }

    uint16_t port=SERVER_PORT;
    uint32_t seed=(uint32_t)GetClock();

    if(argc>=2)
        port=(uint16_t)atoi(argv[1]);

    if(argc>=3)
        seed=(uint32_t)atoi(argv[2]);

    signal(SIGINT, HandleSignal);
    signal(SIGTERM, HandleSignal);

    memset(playerBodies, 0, sizeof(playerBodies));
    memset(playerIDs, UINT32_MAX, sizeof(playerIDs));

	for(uint32_t i=0;i<MAX_EMITTERS;i++)
	{
		emitters[i].entityID=UINT32_MAX;	// No assigned entity ID
		emitters[i].life=-1.0f;		// No life

		const float radius=1.0f;
		const float mass=(1.0f/3000.0f)*(1.33333333f*PI*10.0f)*10.0f;
		const float inertia=0.4f*mass*(10.0f*10.0f);

		emitters[i].body=(RigidBody_t)
		{
			.position=Vec3b(0.0f),

			.velocity=Vec3b(0.0f),
			.force=Vec3b(0.0f),
			.mass=mass,
			.invMass=1.0f/mass,

			.orientation=Vec4(0.0f, 0.0f, 0.0f, 1.0f),
			.angularVelocity=Vec3b(0.0f),
			.inertia=inertia,
			.invInertia=1.0f/inertia,

			.restitution=1.0f,
			.friction=0.5f,

			.type=RIGIDBODY_SPHERE,
			.radius=radius,
		};
	}

	DBGPRINTF(DEBUG_INFO, "vkEngine Dedicated Server\nPort: %d  Seed: %u\n", port, seed);

    if(!EntityList_Init(&entityList))
    {
        DBGPRINTF(DEBUG_ERROR, "Failed to init entity list.\n");
        return 1;
    }

    GenerateWorld(seed);

	NetHost_t *server=NetHost_Create();

	if(!server)
    {
        DBGPRINTF(DEBUG_ERROR, "Failed to init server network.\n");
        EntityList_Destroy(&entityList);
        return 1;
    }

	if(!NetHost_Listen(server, port))
	{
		printf("NetHost_Listen failed on port %d.\n", port);
        EntityList_Destroy(&entityList);
		NetHost_Destroy(server);
		return 1;
	}

	NetRepServer_t *repServer=NetRepServer_Create(server);

    DBGPRINTF(DEBUG_INFO, "Server physics running at %g Hz, networking at %g Hz\n", 1.0/SERVER_PHYSICS_DT, SERVER_NETWORK_RATE);

    double lastTick=GetClock();
    double physicsAccumulator=0.0;
    double networkAccumulator=0.0;

    while(running)
    {
        double now=GetClock();
        double elapsed=now-lastTick;
        lastTick=now;

        if(elapsed>0.25)
            elapsed=0.25;

        physicsAccumulator+=elapsed;
        networkAccumulator+=elapsed;

        uint32_t physicsSteps=0;
        while(physicsAccumulator>=SERVER_PHYSICS_DT&&physicsSteps<SERVER_MAX_PHYSICS_STEPS)
        {
            PhysicsTick(SERVER_PHYSICS_DT);
            physicsAccumulator-=SERVER_PHYSICS_DT;
            physicsSteps++;
        }

        if(physicsAccumulator>=SERVER_PHYSICS_DT)
            physicsAccumulator=fmod(physicsAccumulator, SERVER_PHYSICS_DT);

        if(networkAccumulator>=SERVER_NETWORK_DT)
        {
			NetHost_Receive(server, GetClock());

			NetMsg_t msg={ 0 };

			while(NetHost_Poll(server, &msg))
			{
				if(msg.type==NETMSG_DATA&&msg.size==sizeof(NetGameFire_t)&&msg.data[0]==NETGAME_FIRE)
				{
					NetGameFire_t fire;
					memcpy(&fire, msg.data, sizeof(fire));

					AddServerEmitter(Vec3(fire.position[0], fire.position[1], fire.position[2]), Vec3(fire.velocity[0], fire.velocity[1], fire.velocity[2]), 15.0f);
				}

				if(msg.type==NETMSG_DATA&&msg.size==sizeof(NetGamePlayerState_t)&&msg.data[0]==NETGAME_PLAYER_STATE)
				{
					NetGamePlayerState_t report;
					memcpy(&report, msg.data, sizeof(report));

					// Unreliable, so skip anything older than what we have
					if((int32_t)(report.sequence-playerSequence[msg.peer])>0)
					{
						RigidBody_t *body=&playerBodies[msg.peer];

						playerSequence[msg.peer]=report.sequence;
						memcpy(&body->position, report.state.position, sizeof(report.state.position));
						memcpy(&body->orientation, report.state.orientation, sizeof(report.state.orientation));

						// Keep our velocities until the client has applied every impulse,
						// or its old ones would undo the collision and it'd hit again
						if(!playerImpulse[msg.peer].pending&&report.impulses==playerImpulse[msg.peer].sent)
						{
							memcpy(&body->velocity, report.state.velocity, sizeof(report.state.velocity));
							memcpy(&body->angularVelocity, report.state.angularVelocity, sizeof(report.state.angularVelocity));
						}
					}
				}

				if(msg.type==NETMSG_CONNECT)
				{
					NetRepServer_AddPeer(repServer, msg.peer);
					playerIDs[msg.peer]=AddPlayer(msg.peer);

					playerSequence[msg.peer]=0;

					memset(&playerImpulse[msg.peer], 0, sizeof(playerImpulse[msg.peer]));

					// Send current random seed before anything else.
					NetGameSeed_t seedMessage={ NETGAME_SEED, seed };
					NetHost_Send(server, msg.peer, NET_RELIABLE, &seedMessage, sizeof(seedMessage));

					// Queued before this entity's spawn, so it arrives first
					NetGameYourID_t yourID={ NETGAME_YOUR_ID, playerIDs[msg.peer] };
					NetHost_Send(server, msg.peer, NET_RELIABLE, &yourID, sizeof(yourID));
				}

				if(msg.type==NETMSG_DISCONNECT)
				{
						NetRepServer_RemovePeer(repServer, msg.peer);
						// TODO: need to track peer entity IDs?
						RemovePlayer(msg.peer, playerIDs[msg.peer]);
				}
			}

			SendPlayerImpulses(server);

			NetEntity_Gather(repServer, &entityList, now-physicsAccumulator);
            networkAccumulator=fmod(networkAccumulator, SERVER_NETWORK_DT);

			NetHost_Flush(server, now);

            DBGPRINTF(DEBUG_INFO, "Network average sent: %0.3fk received: %0.3fk            \r", Network_AvgBytesSent/1024.0f, Network_AvgBytesReceived/1024.0f);
            Network_UpdateStats(now);
        }

        const double untilPhysics=SERVER_PHYSICS_DT-physicsAccumulator;
        const double untilNetwork=SERVER_NETWORK_DT-networkAccumulator;
        const double remaining=fmin(untilPhysics, untilNetwork);

		if(remaining>0.0)
            SleepMS((uint32_t)(remaining*1000.0));

		if(_kbhit())
		{
#ifdef WIN32
			int ch=_getch();
#else
			int ch=getchar();
#endif

			if(ch==0x1B) // Escape, quit
				running=false;
			else if(ch=='p') // 'p', re-generate world
			{
				seed=Random();

				NetGameSeed_t seedMessage={ NETGAME_SEED, seed };

				for(uint32_t i=0;i<NETHOST_MAX_PEERS;i++)
					NetHost_Send(server, i, NET_RELIABLE, &seedMessage, sizeof(seedMessage));

				GenerateWorld(seed);
				DBGPRINTF(DEBUG_INFO, "Re-adding players...\n");
				
				for(uint32_t i=0;i<NETHOST_MAX_PEERS;i++)
				{
					if(playerIDs[i]!=UINT32_MAX)
						playerIDs[i]=AddPlayer(i);

				}
			}
			else if(ch=='z') // 'z', "explode" play field
			{
				for(int i=0;i<numAsteroids;i++)
					PhysicsExplode(&asteroids[i]);
			}
		}
    }

	NetRepServer_Destroy(repServer);
	NetHost_Destroy(server);
    EntityList_Destroy(&entityList);

    DBGPRINTF(DEBUG_INFO, "Server shutdown complete.\n");

    return 0;
}
