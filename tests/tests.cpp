#include "GameFiles.h"
#include "scenes.h"
#include <chrono>
#include <cstdio>
#include <map>
static int failed=0;
#define CHECK(x) do{ if(!(x)){++failed;std::printf("FAIL %d: %s\n",__LINE__,#x);} }while(0)
static Obstacles Make(Solid s,bool closed=true){Obstacles o;o.Add(s.v,s.t,closed);o.Build();return o;}
static bool Clean(const Mesh& m,const AlphaMap& a,const Obstacles& o,Transform t={}){ // re-run the detector on the output
	for(auto& tr:m.triangles) for(auto i:tr) if(i>=m.vertices.size()) return false;
	Settings s; s.detail=1.5f; PlantModel again(m,a,s); return again.Trim(t,o).state==Result::State::Untouched; }
static float Area(const Mesh& m){float a=0;for(auto&t:m.triangles)a+=Length(Cross(m.vertices[t[1]].pos-m.vertices[t[0]].pos,m.vertices[t[2]].pos-m.vertices[t[0]].pos))/2;return a;}
static float Height(const Mesh& m,const AlphaMap& a,float x0,float x1){ // tallest visible point
	float h=0; for(auto&t:m.triangles){auto&p=m.vertices[t[0]];auto&q=m.vertices[t[1]];auto&r=m.vertices[t[2]]; for(int i=0;i<=60;++i)for(int j=0;i+j<=60;++j){float f=i/60.f,g=j/60.f,e=1-f-g;
		auto w=p.pos*e+q.pos*f+r.pos*g; float u=p.u*e+q.u*f+r.u*g,v=p.v*e+q.v*f+r.v*g; if(w.x>=x0&&w.x<=x1&&a.texels[std::min(255,int(v*256))*256+std::min(255,int(u*256))]>=128)h=std::max(h,w.z);}} return h;}
template<class F> static int Visible(const Mesh& m,const AlphaMap& a,F&& bad){ // visible spots for which bad(position) holds
	int n=0; for(size_t k=0;k<m.triangles.size();++k){auto&t=m.triangles[k];auto&p=m.vertices[t[0]];auto&q=m.vertices[t[1]];auto&r=m.vertices[t[2]]; for(int i=0;i<12;++i)for(int j=0;i+j<12;++j){float f=(i+.33f)/12,g=(j+.33f)/12,e=1-f-g; if(m.alphaTested[k]&&!a.Opaque(p.u*e+q.u*f+r.u*g,p.v*e+q.v*f+r.v*g))continue; n+=bad(p.pos*e+q.pos*f+r.pos*g);}} return n;}
static float WoodArea(const Mesh& m){float a=0;for(size_t k=0;k<m.triangles.size();++k)if(!m.alphaTested[k]){auto&t=m.triangles[k];a+=Length(Cross(m.vertices[t[1]].pos-m.vertices[t[0]].pos,m.vertices[t[2]].pos-m.vertices[t[0]].pos))/2;}return a;}
int main(){
	auto blades=BladeTexture(); auto leaf=LeafTexture();
	Settings hs; hs.bend=false; Settings ws; ws.kind=Kind::Woody; ws.bend=false; Settings hb; Settings wb; wb.kind=Kind::Woody; wb.maxBend=70;
	Mesh one; Quad(one,{-22,0,0},{44,0,0},{0,0,46});
	PlantModel card(one,blades,hs), tuft(Tuft(),blades,hs), shrub(Shrub(),leaf,ws);
	std::printf("pieces: card %zu tuft %zu shrub %zu\n",card.PieceCount(),tuft.PieceCount(),shrub.PieceCount());

	{ auto r=tuft.Trim({},Make(Box({100,100,0},{120,120,50}))); CHECK(r.state==Result::State::Untouched); }
	{ // a transparent card corner inside an object is not clipping
		auto r=card.Trim({},Make(Box({-30,-5,45},{30,5,60}))); CHECK(r.state==Result::State::Untouched); }
	{ // one blade tip clipped: that blade goes to the crown, the others stay full height
		auto o=Make(Box({14,-5,20},{40,5,60})); auto r=card.Trim({},o);
		CHECK(r.state==Result::State::Changed); CHECK(r.sectionsRemoved>=1&&r.sectionsRemoved<=2);
		float hiR=Height(r.mesh,blades,14,30),hiL=Height(r.mesh,blades,-30,10);
		std::printf("card: removed %d, clipped side height %.1f, other side %.1f\n",r.sectionsRemoved,hiR,hiL);
		CHECK(hiR<8); CHECK(hiL>30); CHECK(Clean(r.mesh,blades,o)); }
	{ // any part of the base in an object: the whole plant goes, blades on the clear side too
		auto o=Make(Box({6,-5,-5},{40,5,60})); auto r=card.Trim({},o); CHECK(r.state==Result::State::Removed); CHECK(r.plantsRemoved==1); }
	{ // two plants in one mesh: only the one rooted in the object goes
		Mesh two=Tuft(); auto n=std::uint32_t(two.vertices.size()); for(auto v:Tuft().vertices){v.pos.x+=120;two.vertices.push_back(v);} for(auto q:Tuft().triangles){two.triangles.push_back({q[0]+n,q[1]+n,q[2]+n});two.alphaTested.push_back(1);}
		PlantModel pair(two,blades,hb); CHECK(pair.PlantCount()==2); CHECK(shrub.PlantCount()==1); auto o=Make(Box({110,-9,-5},{150,9,30})); auto r=pair.Trim({},o);
		CHECK(r.state==Result::State::Changed); CHECK(r.plantsRemoved==1); CHECK(Height(r.mesh,blades,60,200)==0); CHECK(Height(r.mesh,blades,-30,30)>40); CHECK(Clean(r.mesh,blades,o)); }
	{ auto o=Make(Box({-60,-60,-10},{60,60,80})); CHECK(tuft.Trim({},o).state==Result::State::Removed); }
	{ // one branch clips a wall: branch gone, nub left, trunk and the rest intact
		auto o=Make(Box({30,-12,-10},{60,12,90})); auto r=shrub.Trim({},o);
		CHECK(r.state==Result::State::Changed); CHECK(r.nubs>=1); CHECK(r.nubs==r.sectionsRemoved);
		float top=0,full=0;for(auto&t:r.mesh.triangles)for(auto i:t)top=std::max(top,r.mesh.vertices[i].pos.z);
		for(auto&v:Shrub().vertices)full=std::max(full,v.pos.z);
		std::printf("shrub: branches removed %d, leaves %d, nubs %d, area %.0f -> %.0f\n",r.sectionsRemoved,r.leavesRemoved,r.nubs,Area(Shrub()),Area(r.mesh));
		float far=0; for(size_t k=0;k<r.mesh.triangles.size();++k) if(!r.mesh.alphaTested[k]) for(auto i:r.mesh.triangles[k]){auto p=r.mesh.vertices[i].pos; if(std::fabs(p.y)<3&&p.z<40)far=std::max(far,p.x);}
		std::printf("shrub: cut branch now ends %.1f from the trunk centre (wall at 30)\n",far); CHECK(far>3&&far<10);
		CHECK(top>full-1); CHECK(Area(r.mesh)>0.6f*Area(Shrub())); CHECK(Clean(r.mesh,leaf,o)); }
	{ // open sheet (one-sided wall) also counts
		Solid w; w.v={{32,-60,-10},{32,60,-10},{32,60,99},{32,-60,99}}; w.t={{0,1,2},{0,2,3}}; auto o=Make(w,false);
		auto r=shrub.Trim({},o); CHECK(r.state==Result::State::Changed); CHECK(Clean(r.mesh,leaf,o)); }
	// random placements: output must never still clip
	std::mt19937 g(1); std::uniform_real_distribution<float> U(-1,1); int trimmed=0,removed=0,none=0,dirty=0,badcap=0;
	for(int i=0;i<600;++i){ float a=U(g)*3.14f; Transform t; t.rot={Vec3{std::cos(a),-std::sin(a),0},Vec3{std::sin(a),std::cos(a),0},Vec3{0,0,1}}; t.move={U(g)*60,U(g)*60,0}; t.scale=1+U(g)*0.3f;
		auto o=Make(Box({-20+U(g)*8,-15+U(g)*8,-9},{20+U(g)*8,15+U(g)*8,30+U(g)*25})); bool h=i%2; auto r=(h?tuft:shrub).Trim(t,o);
		if(r.state==Result::State::Untouched)++none; else if(r.state==Result::State::Removed)++removed; else {++trimmed; if(!Clean(r.mesh,h?blades:leaf,o,t)){++dirty; Settings s;PlantModel ag(r.mesh,h?blades:leaf,s);auto q=ag.Trim(t,o);std::printf("  dirty i=%d sec %d->%d nubs %d\n",i,r.sectionsRemoved,q.sectionsRemoved,r.nubs);} if(!h&&!r.nubs&&WoodArea(r.mesh)<WoodArea(Shrub())-1)++badcap;} }
	std::printf("random: %d trimmed, %d removed, %d untouched, %d still clipping, %d shrubs without a nub\n",trimmed,removed,none,dirty,badcap); CHECK(dirty==0); CHECK(badcap==0);
	{ Obstacles o; for(int i=0;i<200;++i){auto b=Box({U(g)*2000,U(g)*2000,-9},{0,0,0});auto p=b.v[0];b=Box(p,p+Vec3{60,40,50});o.Add(b.v,b.t,true);} o.Build();
		auto t0=std::chrono::steady_clock::now(); int n=0,c=0; for(;n<20000;++n){Transform t;t.move={U(g)*2048,U(g)*2048,0};c+=tuft.Trim(t,o).state!=Result::State::Untouched;}
		double ms=std::chrono::duration<double,std::milli>(std::chrono::steady_clock::now()-t0).count();
		std::printf("one cell: %d tufts, 200 objects, %d clipping, %.0f ms on one thread\n",n,c,ms); }
	{ // agreed rule: base inside an object = that part is removed, never bent out; tip under a ledge = bent
		PlantModel tb(Tuft(),blades,hb), cb(one,blades,hb);
		auto inside=Make(Box({6,-5,-5},{40,5,60})); auto r=cb.Trim({},inside); CHECK(r.state==Result::State::Removed);
		CHECK(tb.Trim({},Make(Box({-60,-60,-10},{60,60,80}))).state==Result::State::Removed);
		auto ledge=Make(Box({-2,-30,22},{60,30,32})); r=tb.Trim({},ledge); std::printf("ledge: %d bent, %d cut\n",r.bent,r.sectionsRemoved); CHECK(r.bent>0); CHECK(Clean(r.mesh,blades,ledge)); }
	{ // pushed under an object: come out the side, or be removed
		PlantModel tb(Tuft(),blades,hb); auto wide=Make(Box({-300,-300,16},{300,300,30})); auto r=tb.Trim({},wide);
		std::printf("wide slab: state %d, %d bent, %d cut\n",int(r.state),r.bent,r.sectionsRemoved); CHECK(r.bent==0); CHECK(Visible(r.mesh,blades,[](Vec3 p){return p.z>16;})==0);
		CHECK(tb.Trim({},Make(Box({-300,-300,8},{300,300,30}))).state==Result::State::Removed);
		auto narrow=Make(Box({-60,-9,20},{60,9,30})); r=tb.Trim({},narrow); std::printf("narrow slab: %d bent, %d cut, %d visible spots inside it\n",r.bent,r.sectionsRemoved,Visible(r.mesh,blades,[&](Vec3 p){return narrow.Contains(p);})); CHECK(r.bent>0); CHECK(Clean(r.mesh,blades,narrow)); }
	{ // landscape: a slope rising across a tile border
		auto land=[](Obstacles& o,auto height){ for(int cx=-1;cx<=1;++cx)for(int cy=-1;cy<=1;++cy){ std::vector<float> h; for(int j=0;j<33;++j)for(int i=0;i<33;++i)h.push_back(height(cx*4096+i*128.f,cy*4096+j*128.f)); o.AddLand(cx,cy,h);} o.Build(); };
		Obstacles flat; land(flat,[](float,float){return 0.f;}); PlantModel tb(Tuft(),blades,hb), sb(Shrub(),leaf,wb);
		CHECK(tb.Trim({},flat).state==Result::State::Untouched); CHECK(sb.Trim({},flat).state==Result::State::Untouched);
		float hh; Vec3 nn; Obstacles hill; land(hill,[](float x,float){return std::max(0.f,x)*1.6f;}); CHECK(hill.Ground(-0.01f,5,hh,nn)&&std::fabs(hh)<0.1f); CHECK(hill.Ground(64,5,hh,nn)&&std::fabs(hh-102.4f)<0.1f);
		Transform t; t.move={-8,40,0}; auto r=sb.Trim(t,hill); int before=Visible(Shrub(),leaf,[&](Vec3 p){auto w=t.Apply(p);return p.z>6&&hill.Ground(w.x,w.y,hh,nn)&&w.z<hh-0.6f;}); int in=Visible(r.mesh,leaf,[&](Vec3 p){auto w=t.Apply(p);return p.z>6&&hill.Ground(w.x,w.y,hh,nn)&&w.z<hh-0.6f;});
		std::printf("slope over a tile border: %d bent, %d cut, %d leaves, visible spots in the ground %d -> %d\n",r.bent,r.sectionsRemoved,r.leavesRemoved,before,in); CHECK(before>50); CHECK(r.state==Result::State::Changed); CHECK(r.bent>0); CHECK(in==0);
		t.move={0,0,-300}; CHECK(sb.Trim(t,flat).state==Result::State::Removed); }
	{ // plants packed together on a slope with a rock: nothing may cross anything
		Obstacles o; auto b=Box({-40,-30,-20},{30,40,40}); o.Add(b.v,b.t,true); for(int cx=-1;cx<=0;++cx)for(int cy=-1;cy<=0;++cy){std::vector<float> h;for(int j=0;j<33;++j)for(int i=0;i<33;++i)h.push_back(std::max(0.f,cy*4096+j*128.f)*0.5f);o.AddLand(cx,cy,h);} o.Build();
		PlantModel tb(Tuft(),blades,hb), sb(Shrub(),leaf,wb); Field f(o); g.seed(3); struct One{std::vector<std::array<Vec3,3>> before,after;}; std::vector<One> all; std::vector<std::pair<Mesh,Transform>> placed;
		for(int i=0;i<34;++i){ const auto& p=i<8?sb:tb; Mesh m=i<8?Shrub():Tuft(); m.shape.assign(m.triangles.size(),0); Transform t; t.move={U(g)*130,U(g)*130,0}; float h; Vec3 n; o.Ground(t.move.x,t.move.y,h,n); t.move.z=h; f.Place(p,t); all.push_back({p.Visible(m,t),{}}); placed.push_back({m,t}); }
		{ auto done=f.Finish(); for(size_t i=0;i<done.size();++i){ auto& r=done[i]; const auto& p=i<8?sb:tb; if(r.state!=Result::State::Removed)all[i].after=p.Visible(r.state==Result::State::Untouched?placed[i].first:r.mesh,placed[i].second); } CHECK(f.shared>0); }
		auto count=[&](bool after){ int n=0; for(size_t i=0;i<all.size();++i){ Obstacles rest(o,after?all[i].after:all[i].before); for(size_t j=0;j<i;++j) for(auto& q:after?all[j].after:all[j].before){ bool hit=false; for(int k=0;k<3;++k)hit|=rest.HitsSegment(q[k],q[(k+1)%3])||o.Contains(q[k]); n+=hit||rest.Pierces(q[0],q[1],q[2]); } } return n; };
		int before=count(false),after=count(true); size_t kept=0,had=0; for(auto& x:all){kept+=x.after.size();had+=x.before.size();} std::printf("packed plants: touching pieces %d -> %d\n",before,after); CHECK(before>100); CHECK(after==0); CHECK(kept*4>had); }
	{ // bend first, cut only what cannot bend
		PlantModel tb(Tuft(),blades,hb), sb(Shrub(),leaf,wb); int bent=0,cut=0,gone=0,dirt=0,shrubs=0,grass=0; g.seed(1);
		for(int i=0;i<600;++i){ float a=U(g)*3.14f; Transform t; t.rot={Vec3{std::cos(a),-std::sin(a),0},Vec3{std::sin(a),std::cos(a),0},Vec3{0,0,1}}; t.move={U(g)*60,U(g)*60,0}; t.scale=1+U(g)*0.3f;
			auto o=Make(Box({-20+U(g)*8,-15+U(g)*8,-9},{20+U(g)*8,15+U(g)*8,30+U(g)*25})); bool h=i%2; auto r=(h?tb:sb).Trim(t,o);
			if(r.state==Result::State::Removed)++gone; if(r.state!=Result::State::Changed)continue; (h?grass:shrubs)++; bent+=r.bent; cut+=r.sectionsRemoved+r.leavesRemoved; if(!Clean(r.mesh,h?blades:leaf,o,t)){++dirt;std::printf("  dirty %d bent %d cut %d\n",i,r.bent,r.sectionsRemoved);} }
		std::printf("bend mode: %d tufts and %d shrubs changed, %d parts bent, %d cut, %d plants removed, %d still clipping\n",grass,shrubs,bent,cut,gone,dirt); CHECK(dirt==0); CHECK(bent>0);
		Obstacles o; for(int i=0;i<200;++i){Vec3 p{U(g)*2000,U(g)*2000,-9};auto b=Box(p,p+Vec3{60,40,50});o.Add(b.v,b.t,true);} o.Build();
		auto t0=std::chrono::steady_clock::now(); int c=0; for(int n=0;n<20000;++n){Transform t;t.move={U(g)*2048,U(g)*2048,0};c+=tb.Trim(t,o).state!=Result::State::Untouched;}
		std::printf("bend mode, one cell: %d clipping, %.0f ms on one thread\n",c,std::chrono::duration<double,std::milli>(std::chrono::steady_clock::now()-t0).count()); }
	{ // sliding: survives packing, never lets a move into the surface, leaves other moves and all weights alone
		g.seed(7); int into=0,freed=0; for(int i=0;i<20000;++i){ Guard q; auto dir=[&]{Vec3 v{U(g),U(g),U(g)};return v*(1/Length(v));}; q.face=dir(); Vec3 n{U(g)*0.5f,U(g)*0.5f,1}; q.ground=n*(1/Length(n)); q.faceRoom=(U(g)+1)*30; q.groundRoom=(U(g)+1)*30;
			const float p=q.Pack(); CHECK(std::isfinite(p)&&std::fabs(p)>=2); const auto r=Guard::Unpack(p,q.PackLeash()); CHECK(Dot(r.face,q.face)>0.997f); CHECK(Dot(r.ground,q.ground)>0.99f); CHECK(r.faceRoom<=q.faceRoom+0.01f); CHECK(r.groundRoom<=q.groundRoom+0.01f);
			const Vec3 m{U(g)*30,U(g)*30,U(g)*30}, d=r.Slide(m,{}); into+=Dot(d,q.face)<-q.faceRoom-3; if(Dot(m,r.face)>=-r.faceRoom&&Dot(m,r.ground)>=-r.groundRoom)freed+=Length(d-m)>1e-3f; }
		std::printf("sliding: %d of 20000 moves ended inside the face, %d free moves were changed\n",into,freed); CHECK(into<200); CHECK(freed==0);
		const auto none=Guard::Unpack(0.5f,255); const Vec3 m{9,-7,-3}; CHECK(Length(none.Slide(m,{})-m)==0); // ordinary mesh data is not mistaken for a guard
		int hit=0,held=0,walls=0; float weight=0,least=0; for(auto& v:Tuft().vertices)weight=std::max(weight,v.color[3]); PlantModel tb(Tuft(),blades,hb);
		for(float x=12;x<=34;x+=2){ Obstacles o; auto b=Box({x,-60,-10},{x+60,60,90}); o.Add(b.v,b.t,true); o.Build(); Field f(o); f.Place(tb,{}); auto r=f.Finish()[0]; if(r.state==Result::State::Removed)continue; ++walls; CHECK(r.state==Result::State::Changed); CHECK(r.guarded);
			least=0; for(auto& v:r.mesh.vertices)least=std::max(least,v.color[3]); CHECK(least>weight-0.01f);
			for(auto& v:r.mesh.vertices){ const Vec3 push{v.pos.z*1.2f,0,-v.pos.z*0.3f}; hit+=o.Contains(v.pos+push); held+=o.Contains(v.pos+Guard::Unpack(v.guard,v.leash).Slide(push,{})); } }
		std::printf("pushed into %d walls: %d points inside without sliding, %d with\n",walls,hit,held); CHECK(walls>3); CHECK(hit>20); CHECK(held==0);
		Obstacles o; auto b=Box({14,-60,-10},{40,60,90}); o.Add(b.v,b.t,true); o.Build();
		Transform away; away.move={-500,0,0}; Field f2(o); f2.Place(tb,away); CHECK(f2.Finish()[0].state==Result::State::Untouched); }
	{ // moving together: survives packing, and two plants pushed unequally never pass through each other
		g.seed(9); for(int i=0;i<20000;++i){ Guard q; q.shares=true; q.rootX=U(g)*60; q.rootY=U(g)*60; q.weight=(U(g)+1)/2; q.share=(U(g)+1)/4; q.groundRoom=(U(g)+1)*30; q.leash=(U(g)+1)*31; Vec3 n{U(g)*0.5f,U(g)*0.5f,1}; q.ground=n*(1/Length(n));
			const float p=q.Pack(); CHECK(std::isfinite(p)&&std::fabs(p)>=2); const auto r=Guard::Unpack(p,q.PackLeash()); CHECK(r.shares); CHECK(std::fabs(r.rootX-q.rootX)<1.01f&&std::fabs(r.rootY-q.rootY)<1.01f); CHECK(std::fabs(r.weight-q.weight)<0.034f); CHECK(std::fabs(r.share-q.share)<0.009f); CHECK(Dot(r.ground,q.ground)>0.99f); CHECK(r.groundRoom<=q.groundRoom+0.01f); CHECK(r.leash<=q.leash+0.01f); }
		Obstacles none; none.Build(); PlantModel tb(Tuft(),blades,hb); Field f(none); Transform a,b; b.move={26,0,0}; f.Place(tb,a); f.Place(tb,b); const auto done=f.Finish();
		auto pushed=[&](bool share){ // somebody shoves the left plant to the right; the right one is not touched
			std::vector<std::vector<std::array<Vec3,3>>> out; float moved=0; for(int k=0;k<2;++k){ Mesh m=done[k].state==Result::State::Untouched?Tuft():done[k].mesh; const auto& t=k?b:a; auto lean=[&](Vec3 root,float w,Vec3 p){ const Vec3 d=p-root; const float an=(root.x<13?0.9f:0.f)*w*w; return Vec3{d.x*(std::cos(an)-1)+d.z*std::sin(an),0,-d.x*std::sin(an)+d.z*(std::cos(an)-1)}; };
				for(auto& v:m.vertices){ const Vec3 p=t.Apply(v.pos); Vec3 d=lean(t.move,v.color[3],p); const auto q=Guard::Unpack(v.guard,v.leash); if(share&&q.shares)d=d*(1-q.share)+lean(q.Root(t),q.weight,p)*q.share; if(k)moved=std::max(moved,Length(d)); v.pos=t.Undo(p+d); } out.push_back(tb.Visible(m,t)); }
			Obstacles left(none,out[0]); int n=0; for(auto& q:out[1])n+=left.HitsSegment(q[0],q[1])||left.HitsSegment(q[1],q[2])||left.HitsSegment(q[2],q[0])||left.Pierces(q[0],q[1],q[2]); return std::pair{n,moved}; };
		const auto [apart,stillness]=pushed(false); const auto [together,carried]=pushed(true); std::printf("one plant shoved into another: %d touching pieces apart, %d moving together; the neighbour is carried %.1f units\n",apart,together,carried);
		CHECK(done[0].state==Result::State::Changed); CHECK(stillness==0); CHECK(carried>2); CHECK(apart>20); CHECK(together*3<apart); }
	{ // a hollow house (no floor, open door side) still counts as inside; a bare roof does not
		auto b=Box({-100,-100,0},{100,100,120}); std::vector<std::array<std::uint32_t,3>> open; for(auto t:b.t){Vec3 n=Cross(b.v[t[1]]-b.v[t[0]],b.v[t[2]]-b.v[t[0]]); if(n.z<0)continue; open.push_back(t);} Solid house{b.v,open}; auto o=Make(house); CHECK(o.Contains({0,0,40})); CHECK(!o.Contains({0,0,140})); CHECK(!o.Contains({160,0,40}));
		std::vector<std::array<std::uint32_t,3>> top; for(auto t:b.t){Vec3 n=Cross(b.v[t[1]]-b.v[t[0]],b.v[t[2]]-b.v[t[0]]); if(n.z>0)top.push_back(t);} CHECK(!Make(Solid{b.v,top}).Contains({0,0,10})); }
	{ // grass shaders: patched once, refused when unfamiliar
		const std::string shader="cbuffer cb7 : register(b7)\r\n\tfloat4 projSpacePosition = mul(WorldViewProj, msPosition);\r\n\tvsout.PreviousWorldPosition = mul(PreviousWorld, previousMsPosition);\r\n\tfloat4 projSpacePosition = mul(WorldViewProj, msPosition);\r\n\tvsout.PreviousWorldPosition = mul(PreviousWorld, previousMsPosition);\r\n";
		const auto once=PatchGrassShader(shader); CHECK(once.find("#include \"FloraGrowsRight.hlsli\"\r\n")!=std::string::npos); CHECK(PatchGrassShader(once)==once); bool threw=false; try{PatchGrassShader("something else");}catch(const std::exception&){threw=true;} CHECK(threw); }
	std::puts(failed?"FAILED":"ALL PASSED"); return failed!=0;
}
