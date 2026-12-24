#pragma once
#include "FoliageTrim.h"
#include <random>
using namespace ft;
struct Solid { std::vector<Vec3> v; std::vector<std::array<std::uint32_t,3>> t; };
inline Solid Box(Vec3 a, Vec3 b) {
	Solid s;
	for (int i = 0; i < 8; ++i) s.v.push_back({ i&1?b.x:a.x, i&2?b.y:a.y, i&4?b.z:a.z });
	s.t = {{0,2,1},{1,2,3},{4,5,6},{5,7,6},{0,1,4},{1,5,4},{2,6,3},{3,6,7},{0,4,2},{2,4,6},{1,3,5},{3,7,5}};
	return s;
}
inline void Quad(Mesh& m, Vec3 o, Vec3 r, Vec3 up) {
	auto n = Cross(r, up); n = n * (1/Length(n));
	auto b = std::uint32_t(m.vertices.size());
	m.vertices.push_back({o,n,0,1,{1,1,1,0}}); m.vertices.push_back({o+r,n,1,1,{1,1,1,0}});
	m.vertices.push_back({o+r+up,n,1,0,{1,1,1,1}}); m.vertices.push_back({o+up,n,0,0,{1,1,1,1}});
	m.triangles.push_back({b,b+1,b+2}); m.triangles.push_back({b,b+2,b+3});
	m.alphaTested.push_back(1); m.alphaTested.push_back(1);
}
// blades painted on a card, the way most Skyrim grass is made; joined at a short crown
inline AlphaMap BladeTexture(int blades = 7) {
	AlphaMap a{256,256}; a.texels.assign(256*256,0);
	for (int b = 0; b < blades; ++b) {
		float x0 = 18 + b*(220.f/(blades-1)), h = 170 + 70*std::sin(b*2.3f+1), lean = 10*std::sin(b*1.7f);
		for (int y = 0; y < int(h); ++y) { float f = y/h, c = x0+lean*f*f, w = 9*(1-f)+2;
			for (int x = std::max(0,int(c-w)); x <= std::min(255,int(c+w)); ++x) a.texels[(255-y)*256+x]=255; }
	}
	for (int y = 0; y < 10; ++y) for (int x = 10; x < 246; ++x) a.texels[(255-y)*256+x]=255;
	return a;
}
inline AlphaMap LeafTexture() {
	AlphaMap a{64,64}; a.texels.assign(64*64,0);
	for (int y=0;y<64;++y) for (int x=0;x<64;++x) { float dy=(63-y)/63.f, w=0.42f*std::sin(3.14159f*std::min(1.f,dy*0.95f+0.05f)); if (std::fabs(x/63.f-0.5f)<=w) a.texels[y*64+x]=255; }
	return a;
}
inline Mesh Tuft() { Mesh m; for (int i=0;i<3;++i){ float a=i*1.0472f; Vec3 r{std::cos(a)*44,std::sin(a)*44,0}; Quad(m, r*-0.5f, r, {0,0,46}); } return m; }
inline void Tube(Mesh& m, Vec3 a, Vec3 b, float ra, float rb, int rings, bool bottomOpen) {
	auto d=b-a; d=d*(1/Length(d)); Vec3 s=Cross(d,std::fabs(d.z)<0.9f?Vec3{0,0,1}:Vec3{1,0,0}); s=s*(1/Length(s)); auto t=Cross(d,s);
	const int N=8; auto base=std::uint32_t(m.vertices.size());
	for(int r=0;r<=rings;++r) for(int i=0;i<=N;++i){ float f=float(r)/rings,w=i%N*6.28318f/N; auto n=s*std::cos(w)+t*std::sin(w); m.vertices.push_back({a+(b-a)*f+n*(ra+(rb-ra)*f),n,float(i)/N,f}); }
	auto tri=[&](std::uint32_t x,std::uint32_t y,std::uint32_t z){m.triangles.push_back({x,y,z});m.alphaTested.push_back(0);};
	for(std::uint32_t r=0;r<std::uint32_t(rings);++r) for(std::uint32_t i=0;i<N;++i){ auto p=base+r*(N+1)+i,q=p+N+1; tri(p,p+1,q+1); tri(p,q+1,q);}
	(void)bottomOpen; auto c=std::uint32_t(m.vertices.size()); m.vertices.push_back({b,d,0.5f,1}); auto top=base+rings*(N+1);
	for(std::uint32_t i=0;i<N;++i) tri(top+i,top+i+1,c);
}
inline Mesh Shrub() {
	Mesh m; std::mt19937 g(4);
	Tube(m,{0,0,-3},{0,0,60},3.2f,1.6f,8,true);
	for(int i=0;i<7;++i){ float a=i*0.8976f, z=16+i*6.f, len=44-i*3.f; Vec3 d{std::cos(a)*0.85f,std::sin(a)*0.85f,0.45f}; Vec3 s{0,0,z},e=s+d*len; Tube(m,s+d*1.f,e,1.5f,0.7f,5,true);
		for(int l=1;l<=5;++l){ auto p=s+d*(len*(0.35f+0.13f*l)); float w=g()%628/100.f; Vec3 up=Vec3{std::cos(w)*7,std::sin(w)*7,6}; auto r=Cross(up,d); r=r*(8/Length(r)); Quad(m,p-r*0.5f,r,up);} }
	return m;
}
