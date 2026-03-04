#include "parse.h"
#include "texture.h"
#include "dump_png.h"

Texture::Texture(const Parse* parse,std::istream& in)
{
    std::string filename;
    in >> name >> filename >> use_bilinear_interpolation;
    Read_png(data,width,height,filename.c_str());
}

Texture::~Texture()
{
    delete [] data;
}

vec3 Texture::Get_Color(const vec2& uv) const
{
    if(!data || width <= 0 || height <= 0)
        return vec3(0,0,0);

    double u = uv[0] - std::floor(uv[0]);
    double v = uv[1] - std::floor(uv[1]);

    double x = u * width;
    double y = v * height;

    int i = static_cast<int>(std::floor(x));
    int j = static_cast<int>(std::floor(y));

    if(i < 0)        i = 0;
    if(i >= width)   i = width - 1;
    if(j < 0)        j = 0;
    if(j >= height)  j = height - 1;

    int index = j * width + i;
    vec3 color = From_Pixel(data[index]);

    // 🔍 Print debug when Debug_Scope::enable is true
    Pixel_Print("    texture (u,v): ", uv[0], " ", uv[1],
                "  (i,j): ", i, " ", j,
                "  color: ", color);

    return color;
}