#include "reflective_shader.h"
#include "parse.h"
#include "ray.h"
#include "render_world.h"

Reflective_Shader::Reflective_Shader(const Parse* parse,std::istream& in)
{
    in>>name;
    shader=parse->Get_Shader(in);
    in>>reflectivity;
    reflectivity=std::max(0.0,std::min(1.0,reflectivity));
}

vec3 Reflective_Shader::
Shade_Surface(const Render_World& render_world,const Ray& ray,const Hit& hit,
    const vec3& intersection_point,const vec3& normal,int recursion_depth) const
{
    // local shading
    vec3 local_color =
        shader->Shade_Surface(render_world, ray, hit, intersection_point, normal, recursion_depth);

    if(reflectivity <= 0) return local_color;
    if(recursion_depth >= render_world.recursion_depth_limit)
        return (1.0 - reflectivity) * local_color;

    // Use a unit, face-forward normal
    vec3 n = normal.normalized();
    if(dot(ray.direction, n) > 0) n = -n;

    // Perfect mirror reflection
    vec3 d = ray.direction;
    vec3 reflected_dir = d - 2.0 * dot(d, n) * n;

    // Offset off the surface along the normal
    Ray reflected_ray(intersection_point + small_t * n, reflected_dir);

    vec3 reflected_color = render_world.Cast_Ray(reflected_ray, recursion_depth + 1);

    // Standard mix
    return (1.0 - reflectivity) * local_color + reflectivity * reflected_color;
}

