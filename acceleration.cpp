#include "acceleration.h"
#include <algorithm>
#include <limits>

// Helper: convert box to centroid
static vec3 Box_Centroid(const Box& b)
{
    return (b.lo + b.hi) * 0.5;
}

void Acceleration::Build(const std::vector<Object*>& objects_list)
{
    primitives.clear();
    nodes.clear();
    built = false;

    // Collect primitives: (object, part, box)
    for(const Object* obj : objects_list)
    {
        if(!obj) continue;

        // If object has multiple parts (meshes), add one primitive per part
        if(obj->num_parts > 1)
        {
            for(int part = 0; part < obj->num_parts; ++part)
            {
                auto [box, is_full] = obj->Bounding_Box(part);
                if(is_full) continue; // skip "full" sentinel boxes if used
                Primitive p;
                p.obj  = obj;
                p.part = part;
                p.box  = box;
                primitives.push_back(p);
            }
        }
        else
        {
            // Single-part object: use part = -1
            auto [box, is_full] = obj->Bounding_Box(-1);
            if(is_full) continue;
            Primitive p;
            p.obj  = obj;
            p.part = -1;
            p.box  = box;
            primitives.push_back(p);
        }
    }

    if(primitives.empty())
    {
        built = false;
        return;
    }

    // Build BVH recursively
    nodes.reserve(primitives.size() * 2);
    Build_Node(0, (int)primitives.size());

    built = true;
}

// Compute bounding box + min/max centroids for primitives[start,end)
void Acceleration::Compute_Bounds(int start, int end, Box& out_box,
                                  vec3& out_min, vec3& out_max) const
{
    out_box.Make_Empty();

    vec3 min_c(std::numeric_limits<double>::infinity(),
               std::numeric_limits<double>::infinity(),
               std::numeric_limits<double>::infinity());
    vec3 max_c(-std::numeric_limits<double>::infinity(),
               -std::numeric_limits<double>::infinity(),
               -std::numeric_limits<double>::infinity());

    for(int i = start; i < end; ++i)
    {
        out_box = out_box.Union(primitives[i].box);

        vec3 c = Box_Centroid(primitives[i].box);
        min_c[0] = std::min(min_c[0], c[0]);
        min_c[1] = std::min(min_c[1], c[1]);
        min_c[2] = std::min(min_c[2], c[2]);
        max_c[0] = std::max(max_c[0], c[0]);
        max_c[1] = std::max(max_c[1], c[1]);
        max_c[2] = std::max(max_c[2], c[2]);
    }

    out_min = min_c;
    out_max = max_c;
}

int Acceleration::Build_Node(int start, int end)
{
    Node node;
    vec3 min_c, max_c;
    Compute_Bounds(start, end, node.box, min_c, max_c);

    int count = end - start;

    // Leaf if few primitives
    const int leaf_threshold = 4;
    if(count <= leaf_threshold)
    {
        node.left  = -1;
        node.right = -1;
        node.start = start;
        node.count = count;

        int index = (int)nodes.size();
        nodes.push_back(node);
        return index;
    }

    // Choose split axis by extent
    vec3 extent = max_c - min_c;
    int axis = 0;
    if(extent[1] > extent[0]) axis = 1;
    if(extent[2] > extent[axis]) axis = 2;

    // If extent is tiny, make leaf
    if(extent[axis] <= 1e-8)
    {
        node.left  = -1;
        node.right = -1;
        node.start = start;
        node.count = count;

        int index = (int)nodes.size();
        nodes.push_back(node);
        return index;
    }

    // Sort primitives by centroid along that axis
    std::sort(primitives.begin() + start, primitives.begin() + end,
              [axis](const Primitive& a, const Primitive& b)
    {
        vec3 ca = Box_Centroid(a.box);
        vec3 cb = Box_Centroid(b.box);
        return ca[axis] < cb[axis];
    });

    int mid = (start + end) / 2;

    int index = (int)nodes.size();
    nodes.push_back(Node()); // placeholder

    int left_index  = Build_Node(start, mid);
    int right_index = Build_Node(mid, end);

    nodes[index].box   = node.box;
    nodes[index].left  = left_index;
    nodes[index].right = right_index;
    nodes[index].start = -1;
    nodes[index].count = 0;

    return index;
}

void Acceleration::Intersect_Node(const Ray& ray, int node_index,
                                  const Object*& best_obj, Hit& best_hit) const
{
    if(node_index < 0) return;

    const Node& node = nodes[node_index];

    // Box intersection test
    auto [hit_box, t_box] = node.box.Intersection(ray);
    if(!hit_box) return;
    if(best_hit.Valid() && t_box > best_hit.dist) return;

    if(node.left < 0 && node.right < 0)
    {
        // Leaf: test all primitives
        for(int i = 0; i < node.count; ++i)
        {
            const Primitive& p = primitives[node.start + i];
            Hit h = p.obj->Intersection(ray, p.part);
            if(h.Valid() && ( !best_hit.Valid() || h.dist < best_hit.dist))
            {
                best_hit = h;
                best_obj = p.obj;
            }
        }
    }
    else
    {
        // Internal node: recurse
        Intersect_Node(ray, node.left, best_obj, best_hit);
        Intersect_Node(ray, node.right, best_obj, best_hit);
    }
}

std::pair<const Object*, Hit> Acceleration::Closest_Object_Intersection(const Ray& ray) const
{
    const Object* best_obj = nullptr;
    Hit best_hit; // default dist = -1 => invalid

    if(!built || nodes.empty())
        return {best_obj, best_hit};

    Intersect_Node(ray, 0, best_obj, best_hit);
    return {best_obj, best_hit};
}