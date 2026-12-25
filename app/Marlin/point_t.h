#ifndef __POINT_T__
#define __POINT_T__

struct point_t {
  float x, y, z ;
#if 0
  point_t(const float x, const float y, const float z) : x(x), y(y), z(z) {}

  point_t(const float x, const float y) : point_t(x, y, NAN) {}
#endif
point_t(float const x, float const y, float const z ) {
	this->x = x;
	this->y = y;
	this->z = z;
}

};

#endif
