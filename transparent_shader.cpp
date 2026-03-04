#include "transparent_shader.h"
#include "parse.h"
#include "ray.h"
#include "render_world.h"

Transparent_Shader::
Transparent_Shader(const Parse* parse,std::istream& in)
{
    in>>name>>index_of_refraction>>opacity;
    shader=parse->Get_Shader(in);
    assert(index_of_refraction>=1.0);
}

// Use opacity to determine the contribution of this->shader and the Schlick
// approximation to compute the reflectivity.  This routine shades transparent
// objects such as glass.  Note that the incoming and outgoing indices of
// refraction depend on whether the ray is entering the object or leaving it.
// You may assume that the object is surrounded by air with index of refraction
// 1.
vec3 Transparent_Shader::
Shade_Surface(const Render_World& render_world,const Ray& ray,const Hit& hit,
    const vec3& intersection_point,const vec3& normal,int recursion_depth) const
{
    vec3 local_color =
        shader->Shade_Surface(render_world, ray, hit, intersection_point, normal, recursion_depth);

    // If fully opaque or recursion limit reached, just use the base shader
    double alpha = std::max(0.0, std::min(1.0, opacity));
    if(alpha >= 1.0) return local_color;
    if(recursion_depth >= render_world.recursion_depth_limit) return alpha * local_color;

    vec3 d = ray.direction;

    // Face-forward unit normal
    vec3 n = normal.normalized();
    if(dot(d, n) > 0) n = -n; // now dot(d,n) <= 0

    // Determine IORs: air <-> material
    bool entering = (dot(ray.direction, normal) < 0); // using original normal orientation
    double n1 = 1.0;
    double n2 = index_of_refraction;
    if(!entering) std::swap(n1, n2);

    double eta = n1 / n2;

    // cos(theta_i) with face-forward normal
    double cos_i = -dot(d, n);

    // Schlick approximation
    double r0 = (n1 - n2) / (n1 + n2);
    r0 = r0 * r0;
    double R = r0 + (1.0 - r0) * std::pow(1.0 - cos_i, 5.0);

    // Reflection direction
    vec3 reflect_dir = d - 2.0 * dot(d, n) * n;
    Ray reflect_ray(intersection_point + small_t * n, reflect_dir);
    vec3 reflect_color = render_world.Cast_Ray(reflect_ray, recursion_depth + 1);

    // Refraction direction (Snell)
    double k = 1.0 - eta * eta * (1.0 - cos_i * cos_i);

    vec3 refract_color(0,0,0);
    if(k >= 0.0)
    {
        vec3 refract_dir = eta * d + (eta * cos_i - std::sqrt(k)) * n;

        // Send refracted ray to the other side of the surface
        Ray refract_ray(intersection_point - small_t * n, refract_dir);
        refract_color = render_world.Cast_Ray(refract_ray, recursion_depth + 1);
    }
    else
    {
        // Total internal reflection: all reflection
        R = 1.0;
    }

    vec3 transparent_component = R * reflect_color + (1.0 - R) * refract_color;

    // Opacity blends base shader vs transparent behavior
    return alpha * local_color + (1.0 - opacity) * transparent_component;
}