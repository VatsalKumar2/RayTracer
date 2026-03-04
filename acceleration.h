#ifndef __ACCELERATION_H__
#define __ACCELERATION_H__

#include <vector>
#include "box.h"
#include "object.h"
#include "ray.h"
#include "hit.h"

// Forward declarations to avoid circular includes
class Object;
class Ray;

class Acceleration
{
public:
    Acceleration() = default;

    // Build BVH over all objects and their parts.
    // objects_list is typically Render_World::all_objects.
    void Build(const std::vector<Object*>& objects_list);

    // Return closest hit over all primitives. If no hit, returned Hit has dist<0.
    // Returns {closest_object, hit}
    std::pair<const Object*, Hit> Closest_Object_Intersection(const Ray& ray) const;

    bool Is_Built() const { return built; }

private:
    struct Primitive
    {
        const Object* obj;
        int part;   // -1 = whole object, >=0 = triangle index or part id
        Box box;
    };

    struct Node
    {
        Box box;
        int left;      // index of left child node, or -1 if leaf
        int right;     // index of right child node, or -1 if leaf
        int start;     // index into primitives array
        int count;     // number of primitives in this leaf
    };

    std::vector<Primitive> primitives;
    std::vector<Node> nodes;
    bool built = false;

    int Build_Node(int start, int end);
    void Compute_Bounds(int start, int end, Box& out_box, vec3& out_min, vec3& out_max) const;
    void Intersect_Node(const Ray& ray, int node_index,
                        const Object*& best_obj, Hit& best_hit) const;
};

#endif