#include "light.h"
#include "parse.h"
#include "object.h"
#include "phong_shader.h"
#include "ray.h"
#include "render_world.h"

using namespace std;

Phong_Shader::Phong_Shader(const Parse* parse,std::istream& in)
{
    in>>name;
    color_ambient=parse->Get_Color(in);
    color_diffuse=parse->Get_Color(in);
    color_specular=parse->Get_Color(in);
    in>>specular_power;
}

vec3 Phong_Shader::
Shade_Surface(const Render_World& render_world,const Ray& ray,const Hit& hit,
    const vec3& intersection_point,const vec3& normal,int recursion_depth) const
{
    vec3 color(0,0,0); //the color that must be returned

    // determines what the ambient light is
    if(render_world.ambient_color) {
        color = color + color_ambient->Get_Color(hit.uv) * render_world.ambient_color->Get_Color(hit.uv) * render_world.ambient_intensity;
    }

    vec3 n = normal.normalized(); // normal vector
    vec3 v = (-ray.direction).normalized(); // view vector

    for(const Light* light : render_world.lights) { // lights used in a particular scene
        vec3 lightVector = light->position - intersection_point; // actual vector value for light
        vec3 lightDirection = lightVector.normalized(); // the direction of the light vector

        double normalDotLight = dot(n, lightDirection); // cos(theta) of surface normal and direction vector

        // important cases
            // 1.) if normal is positive -> light hits surface
            // 2.) if normal = 0 -> light tangent to surface
            // 3.) if normal is negative -> light hasn't hit surface

        if(normalDotLight <= 0) { continue; } // skip diffuse and spectral calcs if no light hits the surface whatsoever

        if(render_world.enable_shadows) { // shadow checker
            Ray shadow(intersection_point, lightDirection); // used to determine if there is a shadow
                                                           
            auto[shadowObj, shadowHit] = render_world.Closest_Intersection(shadow); // finds distance between intersection and closest object

            if(shadowHit.Valid() && shadowHit.dist < lightVector.magnitude()) { // check to see if this is a valid shadow AND that the distance between shadow and closest object is less than the distance of the ray to the light source
                continue; // if check is true -> a shadow exists, so do not calculate a light for this shadow
            }
        }

        vec3 intensity = light->Emitted_Light(lightVector); // intensity of light at surface
        vec3 lambertianDiffuse = color_diffuse->Get_Color(hit.uv) * normalDotLight; // get the lambertian diffuse reflection
        vec3 r = (2 * normalDotLight* n - lightDirection).normalized(); // direction of specular highlight
        double reflectionDotView = max(0.0, dot(r, v)); // calculate the alignment level of the specular reflection hightlight
        vec3 specularIntensity = color_specular->Get_Color(hit.uv) * pow(reflectionDotView, specular_power); // intensity of the specular highlight
        color = color + intensity * (lambertianDiffuse + specularIntensity); // calculate the total lighting intensity distribution including light's diffuse reflections and specular highlight reflections)
    }

    return color;
}
