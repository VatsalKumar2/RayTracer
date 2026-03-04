// Vatsal Kumar
// 862336120

#include "mesh.h"
#include <fstream>
#include <limits>
#include <string>
#include <algorithm>

// Consider a triangle to intersect a ray if the ray intersects the plane of the
// triangle with barycentric weights in [-weight_tolerance, 1+weight_tolerance]
static const double weight_tolerance = 1e-4;

Mesh::Mesh(const Parse* parse, std::istream& in)
{
    std::string file;
    in >> name >> file;
    Read_Obj(file.c_str());
}

// Read in a mesh from an obj file.  Populates the bounding box and registers
// one part per triangle (by setting number_parts).
void Mesh::Read_Obj(const char* file)
{
    std::ifstream fin(file);
    if(!fin)
    {
        exit(EXIT_FAILURE);
    }
    std::string line;
    ivec3 e, t;
    vec3 v;
    vec2 u;
    while(fin)
    {
        getline(fin,line);

        if(sscanf(line.c_str(), "v %lg %lg %lg", &v[0], &v[1], &v[2]) == 3)
        {
            vertices.push_back(v);
        }

        if(sscanf(line.c_str(), "f %d %d %d", &e[0], &e[1], &e[2]) == 3)
        {
            for(int i=0;i<3;i++) e[i]--;
            triangles.push_back(e);
        }

        if(sscanf(line.c_str(), "vt %lg %lg", &u[0], &u[1]) == 2)
        {
            uvs.push_back(u);
        }

        if(sscanf(line.c_str(), "f %d/%d %d/%d %d/%d", &e[0], &t[0], &e[1], &t[1], &e[2], &t[2]) == 6)
        {
            for(int i=0;i<3;i++) e[i]--;
            triangles.push_back(e);
            for(int i=0;i<3;i++) t[i]--;
            triangle_texture_index.push_back(t);
        }
    }
    num_parts = triangles.size();
}

// Check for an intersection against the ray.  See the base class for details.
Hit Mesh::Intersection(const Ray& ray, int part) const
{
    // Default: no hit (dist = -1 from Hit's default ctor)
    Hit best;

    // If a specific triangle (part) is requested, intersect only that one
    if(part >= 0)
    {
        if(part < (int)triangles.size())
        {
            return Intersect_Triangle(ray, part);
        }
        // Invalid part index: no hit
        return best;
    }

    // Otherwise, intersect against all triangles and keep the closest valid hit
    for(int i = 0; i < (int)triangles.size(); ++i)
    {
        Hit h = Intersect_Triangle(ray, i);
        if(h.dist > small_t && (best.dist < 0 || h.dist < best.dist))
        {
            best = h;
        }
    }

    return best;
}

// Compute the normal direction for the triangle with index part.
vec3 Mesh::Normal(const Ray& ray, const Hit& hit) const
{
    assert(hit.triangle>=0);

    const ivec3& e = triangles[hit.triangle];
    const vec3& A  = vertices[e[0]];
    const vec3& B  = vertices[e[1]];
    const vec3& C  = vertices[e[2]];

    vec3 n = cross(B - A, C - A);
    return n.normalized();
}

// This is a helper routine whose purpose is to simplify the implementation
// of the Intersection routine.  It should test for an intersection between
// the ray and the triangle with index tri.  If an intersection exists,
// record the distance and return true.  Otherwise, return false.
// This intersection should be computed by determining the intersection of
// the ray and the plane of the triangle.  From this, determine (1) where
// along the ray the intersection point occurs (dist) and (2) the barycentric
// coordinates within the triangle where the intersection occurs.  The
// triangle intersects the ray if dist>small_t and the barycentric weights are
// larger than -weight_tolerance.  The use of small_t avoid the self-shadowing
// bug, and the use of weight_tolerance prevents rays from passing in between
// two triangles.
Hit Mesh::Intersect_Triangle(const Ray& ray, int tri) const
{
    // Default: no hit
    Hit hit;

    const ivec3& e = triangles[tri];
    const vec3& A  = vertices[e[0]];
    const vec3& B  = vertices[e[1]];
    const vec3& C  = vertices[e[2]];

    // Triangle edges and normal
    vec3 edge1  = B - A;
    vec3 edge2  = C - A;
    vec3 normal = cross(edge1, edge2);

    // Ray-plane intersection: normal · (endpoint + t*direction - A) = 0
    double denom = dot(normal, ray.direction);
    const double eps = 1e-8;
    if(denom > -eps && denom < eps)
    {
        // Ray is parallel to the triangle's plane (or triangle is degenerate)
        return hit;
    }

    double t = dot(normal, A - ray.endpoint) / denom;
    if(t <= small_t)
    {
        // Intersection behind the ray origin or too close (self-shadowing)
        return hit;
    }

    vec3 P = ray.Point(t);

    // Compute barycentric coordinates of P w.r.t triangle A,B,C
    vec3 v0 = edge1;       // B - A
    vec3 v1 = edge2;       // C - A
    vec3 v2 = P - A;

    double d00 = dot(v0, v0);
    double d01 = dot(v0, v1);
    double d11 = dot(v1, v1);
    double d20 = dot(v2, v0);
    double d21 = dot(v2, v1);

    double denom_bary = d00 * d11 - d01 * d01;
    if(denom_bary == 0.0)
    {
        // Degenerate triangle
        return hit;
    }

    double inv_d = 1.0 / denom_bary;

    double v = (d11 * d20 - d01 * d21) * inv_d;
    double w = (d00 * d21 - d01 * d20) * inv_d;
    double u = 1.0 - v - w;

    // Check barycentric weights within tolerance:
    // all weights in [-weight_tolerance, 1+weight_tolerance]
    if(u < -weight_tolerance || v < -weight_tolerance || w < -weight_tolerance)
        return hit;
    if(u > 1.0 + weight_tolerance || v > 1.0 + weight_tolerance || w > 1.0 + weight_tolerance)
        return hit;

    // Valid intersection
    hit.dist     = t;
    hit.triangle = tri;

    // Barycentric weights for vertices A,B,C
    double b0 = u;
    double b1 = v;
    double b2 = w;

    // If this triangle has associated texture coordinates, interpolate them.
    // triangle_texture_index[tri] stores the indices into the 'uvs' array
    // for each vertex of this triangle.
    if(tri < (int)triangle_texture_index.size())
    {
        const ivec3& ti = triangle_texture_index[tri];

        const vec2& T0 = uvs[ti[0]]; // texcoord at vertex A
        const vec2& T1 = uvs[ti[1]]; // texcoord at vertex B
        const vec2& T2 = uvs[ti[2]]; // texcoord at vertex C

        // Interpolated texture coordinate using barycentric weights
        vec2 tex_uv = b0 * T0 + b1 * T1 + b2 * T2;

        hit.uv = tex_uv;
    }
    else
    {
        // Fallback: no texture coordinates for this triangle.
        // We can store barycentric weights in uv or zero; texture tests will
        // only use triangles that have vt data.
        hit.uv = vec2(b1, b2); // same as storing (v,w) if needed
    }

    return hit;
}

std::pair<Box,bool> Mesh::Bounding_Box(int part) const
{
    if(part<0)
    {
        Box box;
        box.Make_Empty();
        for(const auto& v:vertices)
            box.Include_Point(v);
        return {box,false};
    }

    ivec3 e = triangles[part];
    vec3 A  = vertices[e[0]];
    Box b   = {A,A};
    b.Include_Point(vertices[e[1]]);
    b.Include_Point(vertices[e[2]]);
    return {b,false};
}