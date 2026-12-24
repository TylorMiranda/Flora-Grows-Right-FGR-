#include "FoliageTrim.h"
#include <algorithm>
#include <stdexcept>
#include <tuple>
#include <utility>

namespace ft
{
	static Vec3 Min(Vec3 a, Vec3 b) { return { std::min(a.x, b.x), std::min(a.y, b.y), std::min(a.z, b.z) }; }
	static Vec3 Max(Vec3 a, Vec3 b) { return { std::max(a.x, b.x), std::max(a.y, b.y), std::max(a.z, b.z) }; }
	static bool Touch(Vec3 al, Vec3 ah, Vec3 bl, Vec3 bh)
	{
		return al.x <= bh.x && ah.x >= bl.x && al.y <= bh.y && ah.y >= bl.y && al.z <= bh.z && ah.z >= bl.z;
	}

	// Moller-Trumbore; t is the fraction along a->b
	static bool Hit(Vec3 a, Vec3 b, Vec3 p, Vec3 q, Vec3 r)
	{
		const Vec3 d = b - a, e1 = q - p, e2 = r - p, h = Cross(d, e2);
		const float det = Dot(e1, h);
		if (std::fabs(det) < 1e-12f)
			return false;
		const Vec3 s = a - p;
		const float u = Dot(s, h) / det;
		if (u < 0 || u > 1)
			return false;
		const Vec3 k = Cross(s, e1);
		const float v = Dot(d, k) / det;
		if (v < 0 || u + v > 1)
			return false;
		const float t = Dot(e2, k) / det;
		return t >= 0 && t <= 1;
	}

	void Obstacles::Add(const std::vector<Vec3>& v, const std::vector<std::array<std::uint32_t, 3>>& t, bool closed)
	{
		if (t.empty())
			return;
		Object object{ v[t[0][0]], v[t[0][0]], closed };
		for (const auto& i : t) {
			tris.push_back({ v[i[0]], v[i[1]], v[i[2]], static_cast<std::uint32_t>(objects.size()) });
			for (auto k : i) {
				object.low = Min(object.low, v[k]);
				object.high = Max(object.high, v[k]);
			}
		}
		objects.push_back(object);
	}

	Obstacles::Obstacles(const Obstacles& a_world, const std::vector<std::array<Vec3, 3>>& flora) :
		world(&a_world.Solid())
	{
		tris.reserve(flora.size());
		for (const auto& t : flora)
			tris.push_back({ t[0], t[1], t[2], 0 });
		Build();
	}

	void Obstacles::Build()
	{
		nodes.clear();
		if (!tris.empty())
			Split(0, static_cast<std::uint32_t>(tris.size()));
		for (auto& o : objects)
			o.faces.clear();
		for (std::uint32_t k = 0; k < tris.size(); ++k)
			if (tris[k].object < objects.size())
				objects[tris[k].object].faces.push_back(k);
		for (auto& o : objects)
			if (o.closed && !o.faces.empty())
				Cluster(o);
	}

	std::uint32_t Obstacles::Split(std::uint32_t first, std::uint32_t count)
	{
		const auto id = static_cast<std::uint32_t>(nodes.size());
		Node node{ tris[first].a, tris[first].a, first, count, 0 };
		for (auto i = first; i < first + count; ++i)
			for (auto p : { tris[i].a, tris[i].b, tris[i].c }) {
				node.low = Min(node.low, p);
				node.high = Max(node.high, p);
			}
		nodes.push_back(node);
		if (count <= 4)
			return id;
		const Vec3 size = node.high - node.low;
		const auto axis = size.x > size.y && size.x > size.z ? &Vec3::x : size.y > size.z ? &Vec3::y : &Vec3::z;
		const auto half = count / 2;
		std::nth_element(tris.begin() + first, tris.begin() + first + half, tris.begin() + first + count,
			[&](const Tri& l, const Tri& r) { return l.a.*axis + l.b.*axis + l.c.*axis < r.a.*axis + r.b.*axis + r.c.*axis; });
		Split(first, half);
		const auto right = Split(first + half, count - half);
		nodes[id].right = right;
		nodes[id].count = 0;
		return id;
	}

	template <class F>
	void Obstacles::Walk(Vec3 low, Vec3 high, F&& visit) const
	{
		if (nodes.empty())
			return;
		std::uint32_t stack[64], depth = 0;
		stack[depth++] = 0;
		while (depth) {
			const auto id = stack[--depth];
			const auto& n = nodes[id];
			if (!Touch(low, high, n.low, n.high))
				continue;
			if (!n.count) {
				stack[depth++] = n.right;
				stack[depth++] = id + 1;
				continue;
			}
			for (auto i = n.first; i < n.first + n.count; ++i)
				if (visit(tris[i]))
					return;
		}
	}

	bool Obstacles::Overlaps(Vec3 low, Vec3 high) const
	{
		if (world && world->Overlaps(low, high))
			return true;
		for (const auto& o : objects)
			if (o.closed && Touch(low, high, o.low, o.high))
				return true;
		bool found = false;
		Walk(low, high, [&](const Tri& t) {
			return found = Touch(low, high, Min(t.a, Min(t.b, t.c)), Max(t.a, Max(t.b, t.c)));
		});
		return found;
	}

	bool Obstacles::HitsSegment(Vec3 a, Vec3 b) const
	{
		if (world && world->HitsSegment(a, b))
			return true;
		bool found = false;
		Walk(Min(a, b), Max(a, b), [&](const Tri& t) { return found = Hit(a, b, t.a, t.b, t.c); });
		return found;
	}

	bool Obstacles::Pierces(Vec3 a, Vec3 b, Vec3 c) const
	{
		if (world && world->Pierces(a, b, c))
			return true;
		bool found = false;
		Walk(Min(a, Min(b, c)), Max(a, Max(b, c)), [&](const Tri& t) {
			return found = Hit(t.a, t.b, a, b, c) || Hit(t.b, t.c, a, b, c) || Hit(t.c, t.a, a, b, c);
		});
		return found;
	}

	bool Obstacles::Cast(Vec3 a, Vec3 b, Vec3& at, Vec3& normal) const
	{
		float best = 2;
		const Vec3 d = b - a;
		if (world && world->Cast(a, b, at, normal))
			best = Length(at - a) / std::max(1e-9f, Length(d));
		Walk(Min(a, b), Max(a, b), [&](const Tri& t) {
			if (Hit(a, b, t.a, t.b, t.c)) {
				const Vec3 n = Cross(t.b - t.a, t.c - t.a);
				const float f = Dot(t.a - a, n) / Dot(d, n);
				if (f < best) {
					best = f;
					normal = n * ((Dot(n, d) > 0 ? -1 : 1) / Length(n));
				}
			}
			return false;
		});
		if (best <= 1)
			at = a + d * best;
		return best <= 1;
	}

	static Vec3 Closest(Vec3 p, Vec3 a, Vec3 b, Vec3 c)
	{
		const Vec3 ab = b - a, ac = c - a, n = Cross(ab, ac);
		const float nn = Dot(n, n);
		if (nn > 1e-12f) {
			const Vec3 ap = p - a;
			const float v = Dot(Cross(ap, ac), n) / nn, w = Dot(Cross(ab, ap), n) / nn;
			if (v >= 0 && w >= 0 && v + w <= 1)
				return a + ab * v + ac * w;
		}
		Vec3 best = a;
		float least = 1e30f;
		for (auto [q, r] : { std::pair{ a, b }, std::pair{ b, c }, std::pair{ c, a } }) {
			const Vec3 e = r - q;
			const Vec3 x = q + e * std::clamp(Dot(p - q, e) / std::max(1e-12f, Dot(e, e)), 0.f, 1.f);
			if (const float l = Length(p - x); l < least) {
				least = l;
				best = x;
			}
		}
		return best;
	}

	bool Obstacles::Nearest(Vec3 p, float reach, Vec3& at, Vec3& normal) const
	{
		float best = reach;
		if (world && world->Nearest(p, reach, at, normal))
			best = Length(p - at);
		auto gap = [&](const Node& n) {
			const Vec3 d{ std::max({ n.low.x - p.x, p.x - n.high.x, 0.f }), std::max({ n.low.y - p.y, p.y - n.high.y, 0.f }), std::max({ n.low.z - p.z, p.z - n.high.z, 0.f }) };
			return Length(d);
		};
		std::uint32_t stack[64], depth = 0;
		if (!nodes.empty())
			stack[depth++] = 0;
		while (depth) {
			const auto id = stack[--depth];
			const auto& n = nodes[id];
			if (gap(n) >= best)
				continue;
			if (!n.count) {
				const bool leftFirst = gap(nodes[id + 1]) < gap(nodes[n.right]);
				stack[depth++] = leftFirst ? n.right : id + 1;
				stack[depth++] = leftFirst ? id + 1 : n.right;
				continue;
			}
			for (auto k = n.first; k < n.first + n.count; ++k) {
				const Vec3 q = Closest(p, tris[k].a, tris[k].b, tris[k].c);
				if (const float l = Length(p - q); l < best) {
					best = l;
					at = q;
				}
			}
		}
		if (best >= reach)
			return false;
		normal = best > 1e-5f ? (p - at) * (1 / best) : Vec3{ 0, 0, 1 };
		return true;
	}

	float Obstacles::NearestBeyond(Vec3 p, float reach, Vec3 q, Vec3 n) const
	{
		float best = world ? world->NearestBeyond(p, reach, q, n) : reach;
		Walk(p - Vec3{ reach, reach, reach }, p + Vec3{ reach, reach, reach }, [&](const Tri& t) {
			const std::array<Vec3, 3> c{ t.a, t.b, t.c };
			std::array<Vec3, 4> kept;
			int count = 0;
			for (int i = 0; i < 3; ++i) {
				const Vec3 a = c[i], b = c[(i + 1) % 3];
				const float da = Dot(a - q, n), db = Dot(b - q, n);
				if (da >= 0)
					kept[count++] = a;
				if ((da >= 0) != (db >= 0))
					kept[count++] = a + (b - a) * (da / (da - db));
			}
			for (int i = 2; i < count; ++i)
				best = std::min(best, Length(p - Closest(p, kept[0], kept[i - 1], kept[i])));
			return false;
		});
		return best;
	}

	void Obstacles::AddLand(int cellX, int cellY, std::vector<float> heights)
	{
		if (heights.size() != std::size_t(TilePoints) * TilePoints)
			throw std::invalid_argument("a landscape tile needs 33 x 33 heights");
		land[{ cellX, cellY }] = std::move(heights);
	}

	bool Obstacles::Ground(float x, float y, float& height, Vec3& normal) const
	{
		const int cx = int(std::floor(x / TileSize)), cy = int(std::floor(y / TileSize));
		const auto& tiles = Solid().land;
		const auto it = tiles.find({ cx, cy });
		if (it == tiles.end())
			return false;
		constexpr float Step = TileSize / (TilePoints - 1);
		const float gx = (x - cx * TileSize) / Step, gy = (y - cy * TileSize) / Step;
		const int i = std::clamp(int(gx), 0, TilePoints - 2), j = std::clamp(int(gy), 0, TilePoints - 2);
		const float u = gx - i, v = gy - j;
		const auto at = [&](int a, int b) { return it->second[std::size_t(j + b) * TilePoints + i + a]; };
		const float a = at(0, 0), b = at(1, 0), c = at(0, 1), d = at(1, 1);
		// A square can be split along either diagonal. Use the higher ground so both are respected.
		const auto [h1, x1, y1] = u + v < 1 ? std::tuple(a + (b - a) * u + (c - a) * v, b - a, c - a) : std::tuple(d + (c - d) * (1 - u) + (b - d) * (1 - v), d - c, d - b);
		const auto [h2, x2, y2] = u > v ? std::tuple(a + (b - a) * u + (d - b) * v, b - a, d - b) : std::tuple(a + (d - c) * u + (c - a) * v, d - c, c - a);
		height = std::max(h1, h2);
		normal = h1 >= h2 ? Vec3{ -x1 / Step, -y1 / Step, 1 } : Vec3{ -x2 / Step, -y2 / Step, 1 };
		normal = normal * (1 / Length(normal));
		return true;
	}

	// Share of the view from p that is closed off by the backs of an object's faces. Distant
	// clusters of faces count as one, which changes the result by about a hundredth.
	float Obstacles::Enclosed(std::uint32_t id, Vec3 p) const
	{
		const auto& o = objects[id];
		float sum = 0;
		std::uint32_t stack[64], depth = 0;
		stack[depth++] = 0;
		while (depth) {
			const auto& c = o.clusters[stack[--depth]];
			const Vec3 d = c.centre - p;
			const float l = Length(d);
			if (l > c.radius * 3) {
				sum += Dot(c.area, d) / (l * l * l);
			} else if (c.count) {
				for (auto k = c.first; k < c.first + c.count; ++k) {
					const auto& t = tris[o.faces[k]];
					const Vec3 u = t.a - p, v = t.b - p, w = t.c - p;
					const float lu = Length(u), lv = Length(v), lw = Length(w);
					sum += 2 * std::atan2(Dot(u, Cross(v, w)), lu * lv * lw + Dot(u, v) * lw + Dot(v, w) * lu + Dot(w, u) * lv);
				}
			} else {
				stack[depth++] = c.first;
				stack[depth++] = c.first + 1;
			}
		}
		return sum / 12.5663706f;
	}

	void Obstacles::Cluster(Object& o)
	{
		struct Job { std::uint32_t node, first, count; };
		std::vector<Job> jobs{ { 0, 0, std::uint32_t(o.faces.size()) } };
		o.clusters.assign(1, {});
		auto mid = [&](std::uint32_t f) { return (tris[f].a + tris[f].b + tris[f].c) * (1 / 3.f); };
		while (!jobs.empty()) {
			const auto [node, first, count] = jobs.back();
			jobs.pop_back();
			Vec3 low{ 1e30f, 1e30f, 1e30f }, high{ -1e30f, -1e30f, -1e30f }, area, centre;
			float total = 1e-9f;
			for (auto k = first; k < first + count; ++k) {
				const auto& t = tris[o.faces[k]];
				low = Min(low, Min(t.a, Min(t.b, t.c)));
				high = Max(high, Max(t.a, Max(t.b, t.c)));
				const Vec3 n = Cross(t.b - t.a, t.c - t.a) * 0.5f;
				area = area + n;
				centre = centre + mid(o.faces[k]) * Length(n);
				total += Length(n);
			}
			centre = centre * (1 / total);
			float radius = 0;
			for (auto k = first; k < first + count; ++k)
				for (auto q : { tris[o.faces[k]].a, tris[o.faces[k]].b, tris[o.faces[k]].c })
					radius = std::max(radius, Length(q - centre));
			o.clusters[node] = { centre, area, radius, first, count };
			if (count <= 8)
				continue;
			const Vec3 size = high - low;
			const auto axis = size.x > size.y && size.x > size.z ? &Vec3::x : size.y > size.z ? &Vec3::y : &Vec3::z;
			const auto begin = o.faces.begin() + first;
			std::nth_element(begin, begin + count / 2, begin + count, [&](auto a, auto b) { return mid(a).*axis < mid(b).*axis; });
			const auto next = std::uint32_t(o.clusters.size());
			o.clusters.resize(next + 2);
			o.clusters[node].first = next;
			o.clusters[node].count = 0;
			jobs.push_back({ next, first, count / 2 });
			jobs.push_back({ next + 1, first + count / 2, count - count / 2 });
		}
	}

	bool Obstacles::Contains(Vec3 p) const
	{
		if (world)
			return world->Contains(p);
		for (std::uint32_t id = 0; id < objects.size(); ++id) {
			const auto& o = objects[id];
			if (!o.closed || !Touch(p, p, o.low, o.high))
				continue;
			// Inside means looking at the back of the object nearly all the way round. A roof or
			// tent seen from below shows its back only upward, so standing under one is outside.
			const Vec3 size = o.high - o.low;
			const float run = Length(size) + 1;
			auto behind = [&](Vec3 way) {
				const Vec3 end = p + way * run;
				float best = 2;
				bool back = false;
				Walk(Min(p, end), Max(p, end), [&](const Tri& t) {
					if (t.object == id && Hit(p, end, t.a, t.b, t.c)) {
						const Vec3 n = Cross(t.b - t.a, t.c - t.a);
						const float f = Dot(t.a - p, n) / Dot(end - p, n);
						if (f < best) {
							best = f;
							back = Dot(n, end - p) > 0;
						}
					}
					return false;
				});
				return back;
			};
			const bool roofed = behind({ 0.0137f, 0.0071f, 1 });
			// Houses and hollow cliffs have doors and open backs, so also measure how much of the
			// view is closed off by backs: 1 is fully enclosed, 0 is out in the open.
			if (!roofed) {
				const Vec3 end = p + Vec3{ 0.0137f, 0.0071f, 1 } * run;
				bool above = false;
				Walk(Min(p, end), Max(p, end), [&](const Tri& t) { return above |= t.object == id && Hit(p, end, t.a, t.b, t.c); });
				if (!above)
					continue;
			}
			int sides = 0;
			if (roofed)
				for (Vec3 way : { Vec3{ 0.913f, 0.407f, 0.021f }, Vec3{ -0.407f, 0.913f, 0.017f }, Vec3{ -0.913f, -0.407f, 0.013f }, Vec3{ 0.407f, -0.913f, 0.019f } })
					sides += behind(way);
			if (sides >= 2)  // cliffs are often shells with no back
				return true;
			if (!o.clusters.empty() && Enclosed(id, p) > 0.55f)
				return true;
		}
		return false;
	}
}
