// Student Name: Vatsal Kumar
// Student ID: 862336120

#include "sphere.h"
#include "ray.h"

Sphere::Sphere(const Parse* parse, std::istream& in)
{
    in>>name>>center>>radius;
}

// Determine if the ray intersects with the sphere
Hit Sphere::Intersection(const Ray& ray, int part) const
{
    // TODO;
    vec3 o = ray.endpoint - center; // vector from sphere center to ray endpoint

    // get the coefficients for quadratic eq. 
    double A = dot(ray.direction, ray.direction); 
    double B = 2 * dot(o, ray.direction);
    double C = dot(o, o) - (radius * radius);

    double discriminant = (B * B) - (4 * A * C); // get discriminant for quadratic eq.

    Hit hit;

    if(discriminant < 0) { // if discriminant is negative -> no intersection (imaginary number solutions)
        hit.dist = -1;
        return hit;
    }

    // compute 2 possible intersection distances using quadratic formula
    double disc_sqrt = sqrt(discriminant);
    double t1 = (-B - disc_sqrt) / (2 * A);
    double t2 = (-B + disc_sqrt) / (2 * A);

    double valid_intersection = -1; // initialize intersection to be returned

    if((t1 >= small_t) && ((t1 < t2) || (t2 < small_t))) { // if t1 is smaller than t2 and at least of small_t, choose t1
        valid_intersection = t1;
    }
    else if(t2 >= small_t) { // else if t2 is smaller than t1 and at least of small_t, choose t2
        valid_intersection = t2;
    }

    if(valid_intersection >= small_t) { // when valid intersection is found -> set hit.dist to the same as valid_intersection
        hit.dist = valid_intersection;
    }
    else { // else valid intersection has not been found
        hit.dist = -1;
    }
    return hit;
}

vec3 Sphere::Normal(const Ray& ray, const Hit& hit) const
{
    vec3 normal; // store the normal vector
    vec3 intersection = ray.endpoint + (hit.dist * ray.direction); // calculate the intersection point on sphere 
    normal = (intersection - center).normalized(); // calculate unit normal vector at intersection point on the sphere's surface
    
    return normal;
}

std::pair<Box,bool> Sphere::Bounding_Box(int part) const
{
    return {{center-radius,center+radius},false};
}
