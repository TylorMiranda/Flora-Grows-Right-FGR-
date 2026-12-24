#include "FoliageTrim.h"
#include <algorithm>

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

	void Obstacles::Build()
	{
		nodes.clear();
		if (!tris.empty())
			Split(0, static_cast<std::uint32_t>(tris.size()));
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
		bool found = false;
		Walk(Min(a, b), Max(a, b), [&](const Tri& t) { return found = Hit(a, b, t.a, t.b, t.c); });
		return found;
	}

	bool Obstacles::Pierces(Vec3 a, Vec3 b, Vec3 c) const
	{
		bool found = false;
		Walk(Min(a, Min(b, c)), Max(a, Max(b, c)), [&](const Tri& t) {
			return found = Hit(t.a, t.b, a, b, c) || Hit(t.b, t.c, a, b, c) || Hit(t.c, t.a, a, b, c);
		});
		return found;
	}

	bool Obstacles::Contains(Vec3 p) const
	{
		for (std::uint32_t id = 0; id < objects.size(); ++id) {
			const auto& o = objects[id];
			if (!o.closed || !Touch(p, p, o.low, o.high))
				continue;
			// Slightly skewed so the ray does not run along edges of axis-aligned objects
			const float run = (o.high.z - p.z) + 1;
			const Vec3 end = p + Vec3{ run * 0.0137f, run * 0.0071f, run };
			int crossings = 0;
			Walk(Min(p, end), Max(p, end), [&](const Tri& t) {
				crossings += t.object == id && Hit(p, end, t.a, t.b, t.c);
				return false;
			});
			if (crossings & 1)
				return true;
		}
		return false;
	}
}
