// Student Name: Vatsal Kumar
// Student ID: 862336120

#include "render_world.h"
#include "flat_shader.h"
#include "object.h"
#include "light.h"
#include "ray.h"
#include "misc.h"      // for Debug_Scope and Pixel_Print
#include <limits>

// NOTE: We no longer depend on enable_acceleration here.
// The acceleration structure is always built and used when available.

// Destructor: free allocated objects, shaders, colors, lights
Render_World::~Render_World()
{
    for(auto a:all_objects) delete a;
    for(auto a:all_shaders) delete a;
    for(auto a:all_colors) delete a;
    for(auto a:lights) delete a;
}

// Find and return the Hit structure for the closest intersection.  Be careful
// to ensure that hit.dist>=small_t.
std::pair<Shaded_Object,Hit> Render_World::Closest_Intersection(const Ray& ray) const
{
    Shaded_Object closest_obj;
    Hit closest_hit; // default dist = -1 => invalid

    // If the acceleration structure is built, use it
    if(acceleration.Is_Built())
    {
        auto [obj_ptr, hit] = acceleration.Closest_Object_Intersection(ray);

        if(hit.Valid() && hit.dist >= small_t && obj_ptr)
        {
            closest_hit = hit;

            // Find the corresponding Shaded_Object to get the shader
            for(const auto& so : objects)
            {
                if(so.object == obj_ptr)
                {
                    closest_obj = so;
                    break;
                }
            }
        }

        return {closest_obj, closest_hit};
    }

    // Fallback: brute-force intersection over all objects (original logic)
    double min_t = std::numeric_limits<double>::max(); // smallest intersection distance

    for (const auto& obj : objects)
    {
        Hit obj_hit = obj.object->Intersection(ray, -1); // intersect with whole object

        // If intersection is valid, new dist < min_t and new dist >= small_t
        if(obj_hit.Valid() && obj_hit.dist >= small_t && obj_hit.dist < min_t)
        {
            min_t       = obj_hit.dist; // update smallest distance
            closest_obj = obj;          // update closest object
            closest_hit = obj_hit;      // update associated hit
        }
    }

    return {closest_obj, closest_hit};
}

// set up the initial view ray and call
void Render_World::Render_Pixel(const ivec2& pixel_index)
{
    // set up the initial view ray here
    vec3 camera_pos = camera.position;                     // camera's position in world
    vec3 world_pos  = camera.World_Position(pixel_index);  // world position for this pixel
    vec3 direction  = (world_pos - camera_pos).normalized(); // normalized direction from camera to pixel

    Ray ray(camera_pos, direction);               // primary ray
    vec3 color = Cast_Ray(ray,1);                 // cast ray with recursion depth 1
    camera.Set_Pixel(pixel_index,Pixel_Color(color)); // write color to pixel
}

void Render_World::Render()
{
    // Always build acceleration structure once before rendering.
    // This will create a BVH over all objects/parts (triangles).
    acceleration.Build(all_objects);

    for(int j=0;j<camera.number_pixels[1];j++)
        for(int i=0;i<camera.number_pixels[0];i++)
            Render_Pixel(ivec2(i,j));
}

// cast ray and return the color of the closest intersected surface point,
// or the background color if there is no object intersection
vec3 Render_World::Cast_Ray(const Ray& ray,int recursion_depth) const
{
    Debug_Scope scope; // initialize the debug scope

    Pixel_Print("cast ray (end: ", ray.endpoint, "; dir: ", ray.direction, ")");

    vec3 color; // store the color of the ray

    // 🔍 Heavy per-object intersection debug: only do this for the debug pixel.
    // Debug_Scope::enable is only true for the one pixel chosen via -x/-y.
    if(Debug_Scope::enable)
    {
        for(const auto & obj : objects)
        {
            Hit obj_hit = obj.object->Intersection(ray, -1);

            if(obj_hit.Valid())
            {
                Pixel_Print(" intersect test with ", obj.object->name,
                            "; hit: (dist: ", obj_hit.dist,
                            "; triangle: ", obj_hit.triangle,
                            "; uv: (", obj_hit.uv[0], " ", obj_hit.uv[1],"))");
            }
            else
            {
                Pixel_Print(" no intersection with ", obj.object->name);
            }
        }
    }

    // Use (possibly accelerated) closest intersection for shading
    auto [closest_obj, hit] = Closest_Intersection(ray);

    if (hit.Valid())
    {
        vec3 intersection = ray.endpoint + hit.dist * ray.direction; // intersection point
        Pixel_Print(" closest intersection; obj: ", closest_obj.object->name,
                    "; hit: (dist: ", hit.dist,
                    "; triangle ", hit.triangle,
                    "; uv: (", hit.uv[0], " ", hit.uv[1], "))");

        vec3 normal = closest_obj.object->Normal(ray, hit); // surface normal

        Pixel_Print("call Shade_Surface with location ", intersection,
                    "; normal: ", normal);

        color = closest_obj.shader->Shade_Surface(*this, ray, hit,
                                                  intersection, normal,
                                                  recursion_depth);

        Pixel_Print(" flat shader; color: (", color[0], " ",
                    color[1], " ", color[2], ")");
    }
    else if (background_shader)
    {
        // No object hit: use background shader
        color = background_shader->Shade_Surface(*this, ray, hit,
                                                 ray.endpoint, ray.direction,
                                                 recursion_depth);
    }
    else
    {
        // No background shader: return black
        color = vec3(0,0,0);
    }

    return color;
}