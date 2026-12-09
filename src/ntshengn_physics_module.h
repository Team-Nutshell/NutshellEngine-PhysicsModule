#pragma once
#include "../Common/modules/ntshengn_physics_module_interface.h"
#include "../Common/utils/ntshengn_utils_math.h"
#include <set>
#include <vector>
#include <unordered_map>

#define CAPSULE_RADIUS_INFLATED 0.01f

struct ObjectDuringCollisionResponseState {
	NtshEngn::Math::vec3 position = NtshEngn::Math::vec3(0.0f, 0.0f, 0.0f);
	NtshEngn::Math::vec3 linearVelocity = NtshEngn::Math::vec3(0.0f, 0.0f, 0.0f);
	NtshEngn::Math::vec3 angularVelocity = NtshEngn::Math::vec3(0.0f, 0.0f, 0.0f);
};

struct AABB {
	NtshEngn::Math::vec3 position;
	NtshEngn::Math::vec3 size;
};

struct OctreeData {
	NtshEngn::Entity entity;
	bool isStatic;
	AABB aabb;
	std::set<std::string> excludedEntityGroups;
};

struct BroadphaseCollision {
	NtshEngn::Entity entity1;
	NtshEngn::Entity entity2;

	bool operator<(const BroadphaseCollision& other) const {
		size_t hash = static_cast<size_t>(entity1) + (static_cast<size_t>(entity2) << 8);
		size_t otherHash = static_cast<size_t>(other.entity1) + (static_cast<size_t>(other.entity2) << 8);

		return hash < otherHash;
	}
};

struct NarrowphaseCollision {
	NtshEngn::Entity entity1;
	NtshEngn::Entity entity2;
	NtshEngn::Math::vec3 intersectionNormal;
	float intersectionDepth;
	std::vector<std::pair<NtshEngn::Math::vec3, NtshEngn::Math::vec3>> relativeIntersectionPoints;

	bool operator<(const NarrowphaseCollision& other) const {
		size_t hash = static_cast<size_t>(entity1) + (static_cast<size_t>(entity2) << 8);
		size_t otherHash = static_cast<size_t>(other.entity1) + (static_cast<size_t>(other.entity2) << 8);

		return hash < otherHash;
	}
};

namespace NtshEngn {

	class PhysicsModule : public PhysicsModuleInterface {
	public:
		PhysicsModule() : PhysicsModuleInterface("NutshellEngine Euler Physics Module") {}

		void init();
		void update(float dt);
		void destroy();

		// Returns an IntersectionInformation structure containing information about the intersection
		IntersectionInformation intersect(const ColliderShape& collider1, const ColliderShape& collider2);

		// Returns a RaycastInformation structure containing information about the raycast
		RaycastInformation raycast(const Math::vec3& rayOrigin, const Math::vec3& rayDirection, float tMin, float tMax, const ColliderShape& collider);
		// Returns a list of RaycastInformation structures containing information about the hit entities
		std::vector<std::pair<Entity, RaycastInformation>> raycastAll(const Math::vec3& rayOrigin, const Math::vec3& rayDirection, float tMin, float tMax);

		// Sets the constant forces
		void setConstantForces(const Math::vec3& constantForces);
		// Returns the constant forces
		Math::vec3 getConstantForces();

		// Returns the entities render states
		const std::unordered_map<Entity, PhysicsRenderState>& getRenderStates();

		// Sets the number of physics updates per second
		void setPhysicsUpdatesPerSecond(uint32_t physicsUpdatesPerSecond);
		// Returns the number of physics updates per second
		uint32_t getPhysicsUpdatesPerSecond();

	public:
		const ComponentMask getComponentMask() const;

		void onEntityComponentRemoved(Entity entity, Component componentID);

	private:
		void eulerIntegrator(float dtSeconds);
		void collisionsDetection();
		void collisionsResponse();

		void collisionsBroadphase();
		void collisionsNarrowphase();

		IntersectionInformation intersect(const ColliderBox& box1, const ColliderBox& box2);
		IntersectionInformation intersect(const ColliderBox& box, const ColliderSphere& sphere);
		IntersectionInformation intersect(const ColliderBox& box, const ColliderCapsule& capsule);
		IntersectionInformation intersect(const ColliderSphere& sphere1, const ColliderSphere& sphere2);
		IntersectionInformation intersect(const ColliderSphere& sphere, const ColliderCapsule& capsule);
		IntersectionInformation intersect(const ColliderCapsule& capsule1, const ColliderCapsule& capsule2);

		IntersectionInformation intersect(const ColliderSphere& sphere, const ColliderBox& box);
		IntersectionInformation intersect(const ColliderCapsule& capsule, const ColliderBox& box);
		IntersectionInformation intersect(const ColliderCapsule& capsule, const ColliderSphere& sphere);

		Math::vec3 getCenter(const ColliderShape& collider);
		Math::vec3 getCenter(const ColliderSphere& sphere);
		Math::vec3 getCenter(const ColliderBox& box);
		Math::vec3 getCenter(const ColliderCapsule& capsule);

		void transform(ColliderShape& collider, const Math::vec3& translation, const Math::quat& rotation, const Math::vec3& scale);
		void transform(ColliderBox& box, const Math::vec3& translation, const Math::quat& rotation, const Math::vec3& scale);
		void transform(ColliderSphere& sphere, const Math::vec3& translation, const Math::quat& rotation, const Math::vec3& scale);
		void transform(ColliderCapsule& capsule, const Math::vec3& translation, const Math::quat& rotation, const Math::vec3& scale);

		Math::vec3 closestPointOnSegment(const Math::vec3& point, const Math::vec3& segmentA, const Math::vec3& segmentB);
		std::pair<Math::vec3, Math::vec3> closestPointSegmentSegment(const Math::vec3& segmentA1, const Math::vec3& segmentA2, const Math::vec3& segmentB1, const Math::vec3& segmentB2);

		float squaredDistanceLineBoxFace(uint8_t index0, uint8_t index1, uint8_t index2, Math::vec3& point, const Math::vec3& direction, const Math::vec3& boxHalfExtent, const Math::vec3& halfExtentToPoint, float& distanceToLineOrigin);
		float squaredDistanceLineBoxNo0(Math::vec3& point, const Math::vec3& direction, const Math::vec3& boxHalfExtent, float& distanceToLineOrigin);
		float squaredDistanceLineBoxOne0(uint8_t index0, uint8_t index1, uint8_t index2, Math::vec3& point, const Math::vec3& direction, const Math::vec3& boxHalfExtent, float& distanceToLineOrigin);
		float squaredDistanceLineBoxTwo0(uint8_t index0, uint8_t index1, uint8_t index2, Math::vec3& point, const Math::vec3& direction, const Math::vec3& boxHalfExtent, float& distanceToLineOrigin);
		float squaredDistanceLineBoxThree0(Math::vec3& point, const Math::vec3& boxHalfExtent);
		float squaredDistanceLineBox(const Math::vec3& lineOrigin, const Math::vec3& lineDirection, const ColliderBox& box, const Math::mat4& boxRotation, float& distanceToLineOrigin, Math::vec3& linePointOnBox);
		float squaredDistancePointBox(const Math::vec3& point, const ColliderBox& box, const Math::mat4& boxRotation, Math::vec3& pointOnBox);
		float squaredDistanceSegmentBox(const Math::vec3& segmentA, const Math::vec3& segmentB, const ColliderBox& box, const Math::mat4& boxRotation, float& distanceToSegmentOrigin, Math::vec3& segmentPointOnBox);

		void boxCapsuleIntersectionInformationRay(const ColliderBox& box, const Math::mat4& boxRotation, const ColliderCapsule& capsule, const Math::vec3& normal, IntersectionInformation& intersectionInformation);
		void boxCapsuleIntersectionInformationEdge(const ColliderBox& box, const Math::mat4& boxRotation, const ColliderCapsule& capsule, const Math::vec3& normal, IntersectionInformation& intersectionInformation);
		void boxCapsuleIntersectionInformationEdgeThin(const ColliderBox& box, const Math::mat4& boxRotation, const ColliderCapsule& capsule, const Math::vec3& normal, IntersectionInformation& intersectionInformation);
		bool boxCapsuleOverlap(const ColliderBox& box, const Math::mat4& boxRotation, const ColliderCapsule& capsule, float& penetrationDepth, Math::vec3& separatingAxis);
		bool boxCapsuleTestAxis(const ColliderBox& box, const Math::mat4& boxRotation, const ColliderCapsule& capsule, const Math::vec3& axis, float& penetrationDepth);

		std::vector<Math::vec3> clipEdgesToBox(const std::array<std::pair<Math::vec3, Math::vec3>, 12>& edges, const ColliderBox& box, const Math::mat4& boxRotation);

		RaycastInformation raycast(const Math::vec3& rayOrigin, const Math::vec3& rayDirection, float tMin, float tMax, const ColliderBox& box);
		RaycastInformation raycast(const Math::vec3& rayOrigin, const Math::vec3& rayDirection, float tMin, float tMax, const ColliderSphere& sphere);
		RaycastInformation raycast(const Math::vec3& rayOrigin, const Math::vec3& rayDirection, float tMin, float tMax, const ColliderCapsule& capsule);

		void scriptsPhysicsUpdate(float dt);

	private:
		uint32_t m_maxIterations = 60;
		uint32_t m_iterations = 60;
		float m_maxDeltaTime = 1.0f / 60.0f;
		float m_timeAccumulator = 0.0f;

		Math::vec3 m_constantForces = Math::vec3(0.0f, -9.81f, 0.0f);

		std::unordered_map<Entity, PhysicsRenderState> m_previousRenderStates;
		std::unordered_map<Entity, PhysicsRenderState> m_currentRenderStates;
		std::unordered_map<Entity, PhysicsRenderState> m_renderStates;
		std::unordered_map<Entity, PhysicsRenderState> m_emptyRenderStates;

		std::set<BroadphaseCollision> m_broadphaseCollisions;
		std::vector<NarrowphaseCollision> m_narrowphaseCollisions;

		std::vector<NarrowphaseCollision> m_previousNarrowphaseCollisions;
	};

}