// Student Name: Vatsal Kumar
// Student ID: 862336120

#include "plane.h"
#include "hit.h"
#include "ray.h"
#include <cfloat>
#include <limits>

Plane::Plane(const Parse* parse,std::istream& in)
{
    in>>name>>x>>normal;
    normal=normal.normalized();
}

// Intersect with the plane.  The plane's normal points outside.
Hit Plane::Intersection(const Ray& ray, int part) const
{
    double denominator = dot(ray.direction, normal); // get dot product between ray's direction and plane's normal to check if ray is parallel to plane
    Hit hit;

    if(fabs(denominator) < 1e-8) { // if denominator is very small -> no intersection (ray is parallel to plane)
        hit.dist = -1;
        return hit;
    }

    double intersection_dist = dot((x - ray.endpoint), normal) / denominator; // calculate intersection distance along ray using plane equation
                                                                                      // x = point on plane
    if(intersection_dist >= small_t) { // if intersection is in front of the ray endpoint, set hit.dist to the intersection distance
        hit.dist = intersection_dist;
    }
    else { // else if intersection is behind or there is no intersection
        hit.dist = -1;
    }
    return hit;
}

vec3 Plane::Normal(const Ray& ray, const Hit& hit) const
{
    return normal;
}

std::pair<Box,bool> Plane::Bounding_Box(int part) const
{
    Box b;
    b.Make_Full();
    return {b,true};
}
