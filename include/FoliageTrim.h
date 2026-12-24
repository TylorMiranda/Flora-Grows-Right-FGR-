// Foliage trimming core. No Skyrim or SKSE dependency, so it can be tested anywhere.
//
// PlantModel: built once per mesh and shared by every instance of it. Splits the
//             mesh into fine pieces, drops transparent ones, measures distance from
//             the ground along the plant, and derives the branching structure.
// Trim():     run per placed plant. Finds clipping parts, traces each back, cuts.
#pragma once
#include <array>
#include <cmath>
#include <cstdint>
#include <map>
#include <utility>
#include <vector>

namespace ft
{
	struct Vec3
	{
		float x{}, y{}, z{};
		Vec3 operator+(Vec3 o) const { return { x + o.x, y + o.y, z + o.z }; }
		Vec3 operator-(Vec3 o) const { return { x - o.x, y - o.y, z - o.z }; }
		Vec3 operator*(float s) const { return { x * s, y * s, z * s }; }
	};
	inline float Dot(Vec3 a, Vec3 b) { return a.x * b.x + a.y * b.y + a.z * b.z; }
	inline Vec3 Cross(Vec3 a, Vec3 b) { return { a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z, a.x * b.y - a.y * b.x }; }
	inline float Length(Vec3 a) { return std::sqrt(Dot(a, a)); }

	struct Vertex
	{
		Vec3 pos, normal;
		float u{}, v{};
		std::array<float, 4> color{ 1, 1, 1, 1 };  // alpha carries wind weight in Skyrim grass
		Vec3 tangent, bitangent;
		float guard{};  // packed faces this point slides along when it moves, see Guard. 0 is none
		std::uint8_t leash{ 255 };  // how far it can move before meeting any other face, see Guard
	};

	struct Mesh
	{
		std::vector<Vertex> vertices;
		std::vector<std::array<std::uint32_t, 3>> triangles;
		std::vector<std::uint8_t> alphaTested;  // per triangle: 1 = leaf/blade card, 0 = solid
		std::vector<std::uint8_t> shape;        // per triangle: which shape of the file it came from
	};

	struct AlphaMap  // diffuse alpha channel; leave empty for opaque meshes
	{
		int width{}, height{};
		std::vector<std::uint8_t> texels;
		std::uint8_t threshold{ 128 };
		bool Opaque(float u, float v) const;
		// Whether any visible texel lies in a triangle of texture space. Exact, so nothing slips through.
		bool Touches(const std::array<std::array<float, 2>, 3>& uv) const;
		void Index();                      // optional: makes Touches much faster
		std::vector<std::uint32_t> below{};  // running count of visible texels, made by Index
	};

	enum class Kind { Herbaceous, Woody };

	struct Settings
	{
		Kind kind{ Kind::Herbaceous };
		float detail{ 1.5f };        // piece size in game units
		float groundHeight{ 1.5f };  // model-space height at or under which tissue is rooted
		float nubLength{ 4.0f };     // woody stub left past the joint
		float minBranch{ 6.0f };     // shorter offshoots are not treated as branches
		bool bend{ true };           // try bending before cutting
		float maxBend{ 110.0f };     // degrees from base to tip; about 70 suits woody plants
		float crownHeight{ 8.0f };   // herbaceous forks below this are separate shoots
	};

	struct Transform  // world = rot * (p * scale) + move
	{
		std::array<Vec3, 3> rot{ Vec3{ 1, 0, 0 }, Vec3{ 0, 1, 0 }, Vec3{ 0, 0, 1 } };
		Vec3 move;
		float scale{ 1 };
		Vec3 Turn(Vec3 v) const { return { Dot(rot[0], v), Dot(rot[1], v), Dot(rot[2], v) }; }
		Vec3 Apply(Vec3 p) const { return Turn(p * scale) + move; }
		Vec3 TurnBack(Vec3 v) const { return rot[0] * v.x + rot[1] * v.y + rot[2] * v.z; }
		Vec3 Undo(Vec3 p) const { return TurnBack(p - move) * (1 / scale); }
	};

	class Obstacles;

	// Wind and passing characters move grass in the game's shader, long after this tool has run.
	// Each vertex carries the object face and the ground nearest to it, packed into one float
	// and one byte that Skyrim leaves unused for grass. shaders/FloraGrowsRight.hlsli reads it and turns any
	// movement into the face into movement along it. Wind and collision weights stay untouched.
	struct Guard
	{
		static constexpr float Reach = 62;  // further away than anything sways
		Vec3 face, ground;                  // model space, pointing away from the surface
		float faceRoom{ Reach }, groundRoom{ Reach };  // world units it can move before touching
		float leash{ Reach };                          // world units to the next face, one the two planes miss
		// Or, for a point close to another swaying plant: that plant, so the two move together.
		// Its root is measured from this plant's root. share runs from 0 to a half; at a half
		// both plants move by the same amount, the average of what each would do alone.
		bool shares{};
		static constexpr float FarRoot = 96;
		float rootX{}, rootY{};  // world units, up to FarRoot
		float weight{};          // the neighbour's own wind weight at that point
		float share{};
		static constexpr float Together = 32;  // distance at which plants start to feel each other
		float Pack() const;
		std::uint8_t PackLeash() const;
		static Guard Unpack(float packed, std::uint8_t leash);
		Vec3 Root(const Transform& transform) const;  // the neighbour's root in the world
		Vec3 Slide(Vec3 move, const Transform& transform) const;  // same maths as the shader
	};
	// A bit of a swaying plant that others may press against
	struct Tissue { std::array<Vec3, 3> at; float weight; std::uint32_t owner; Vec3 root; };
	// Fills in guard for every vertex. True if anything is close enough to matter.
	bool AddGuards(Mesh& mesh, const Transform& transform, const Obstacles& obstacles, const std::vector<Tissue>& neighbours = {});

	// Everything a plant may clip: objects, plus the landscape as separate height tiles,
	// because plants are rooted in the ground and only their upper parts must stay out of it.
	class Obstacles
	{
	public:
		// closed: has an inside, so tissue within it counts as clipping. Real game rocks have no
		// bottom face, which is fine; faces must point outward, as they do in game meshes.
		void Add(const std::vector<Vec3>& vertices, const std::vector<std::array<std::uint32_t, 3>>& triangles, bool closed);
		void Build();
		// Other plants, laid over the world below. They must not be crossed either, but
		// growing among them or beneath them is fine, so they never count as rock.
		Obstacles() = default;
		Obstacles(const Obstacles& world, const std::vector<std::array<Vec3, 3>>& flora);
		const Obstacles& Solid() const { return world ? *world : *this; }
		// One landscape tile (an exterior cell): 33 x 33 heights, rows going north, 128 units apart.
		// Add the neighbouring tiles too, so plants near a border see the ground across it.
		static constexpr int TilePoints = 33;
		static constexpr float TileSize = 4096;
		void AddLand(int cellX, int cellY, std::vector<float> heights);
		bool HasLand() const { return !Solid().land.empty(); }
		bool Ground(float x, float y, float& height, Vec3& normal) const;
		bool Overlaps(Vec3 low, Vec3 high) const;
		bool HitsSegment(Vec3 a, Vec3 b) const;
		bool Pierces(Vec3 a, Vec3 b, Vec3 c) const;  // an object's edge passes through this triangle
		bool Contains(Vec3 p) const;
		// First surface met going from a to b. The normal faces a.
		bool Cast(Vec3 a, Vec3 b, Vec3& at, Vec3& normal) const;
		// Closest surface within reach. The normal points from the surface to p.
		bool Nearest(Vec3 p, float reach, Vec3& at, Vec3& normal) const;
		// Distance to the closest surface in front of a plane through q facing n, or reach
		float NearestBeyond(Vec3 p, float reach, Vec3 q, Vec3 n) const;

	private:
		struct Tri { Vec3 a, b, c; std::uint32_t object; };
		struct Node { Vec3 low, high; std::uint32_t first, count, right; };
		struct Bunch { Vec3 centre, area; float radius; std::uint32_t first, count; };  // count 0: two bunches at first
		struct Object { Vec3 low, high; bool closed; std::vector<std::uint32_t> faces; std::vector<Bunch> clusters; };
		float Enclosed(std::uint32_t id, Vec3 p) const;
		void Cluster(Object& object);
		std::uint32_t Split(std::uint32_t first, std::uint32_t count);
		template <class F> void Walk(Vec3 low, Vec3 high, F&& visit) const;
		std::vector<Tri> tris;
		std::vector<Node> nodes;
		std::vector<Object> objects;
		const Obstacles* world{};
		std::map<std::pair<int, int>, std::vector<float>> land;
	};

	struct Result
	{
		enum class State { Untouched, Changed, Removed } state{ State::Untouched };
		Mesh mesh;  // model space; only filled when Changed
		int plantsRemoved{};    // whole plants: base inside an object, underground, or nothing left but a stump
		int bent{};             // shoots or branches bent clear
		int forced{};           // of those, ones that needed the plain arc because growth found no way
		int sectionsRemoved{};  // stems, blades or branches
		int leavesRemoved{};    // leaves and twigs that had no room
		int nubs{};
		int slivers{};          // bits removed by the final scrub
		bool guarded{};         // an object is near enough for its sway to be held back
		int reseated{};         // plants moved up or down onto the ground
	};

	class PlantModel
	{
	public:
		PlantModel(Mesh source, const AlphaMap& alpha, const Settings& settings) : PlantModel(std::move(source), std::vector{ alpha }, settings) {}
		PlantModel(Mesh source, const std::vector<AlphaMap>& alphas, const Settings& settings);  // one map per shape
		static constexpr std::uint32_t All = 0xFFFFFFFF;
		// only: handle a single plant of the mesh and leave the others out of the result.
		// rebuild: return its mesh even when nothing had to change.
		Result Trim(const Transform& transform, const Obstacles& obstacles, std::uint32_t only = All, bool rebuild = false) const;
		// Everything visible of a mesh, as small triangles in world space
		std::vector<std::array<Vec3, 3>> Visible(const Mesh& mesh, const Transform& transform, std::vector<float>* weights = nullptr) const;
		std::pair<Vec3, Vec3> Bounds(const Transform& transform) const;
		// Last resort: takes out any visible sliver that still touches something
		int Scrub(Mesh& mesh, const Transform& transform, const Obstacles& obstacles) const;
		std::pair<Vec3, Vec3> PlantBounds(std::uint32_t plant, const Transform& transform) const;
		Vec3 Foot(std::uint32_t plant) const;  // where a plant of this mesh meets the ground
		std::uint32_t PlantCount() const { return plantCount; }
		std::size_t PieceCount() const { return pieces.size(); }

	private:
		// Rolls a shoot into an arc from its base. Keeps its length and carries its leaves along.
		struct Bend
		{
			Vec3 base, along, toward;
			float length{ 1 }, angle{};
			Vec3 Turn(Vec3 v, float a) const;
			Vec3 Apply(Vec3 p) const;
			float AngleAt(Vec3 p) const;
			// When grown, each section has its own turn and joint instead of one shared arc
			bool grown{};
			std::vector<std::array<Vec3, 3>> turn;  // by section
			std::vector<Vec3> joint, moved;
			std::vector<std::uint8_t> shed;         // by section: small parts lost because they had no room
		};
		using Matrix = std::array<Vec3, 3>;
		// Position (and turn) of p when it is carried by the tissue at a given point
		Vec3 Carry(const Bend& bend, std::uint32_t by, Vec3 p, Matrix* turn = nullptr) const;
		bool Grow(std::uint32_t top, const std::vector<std::uint8_t>& member, const Transform& transform, const Obstacles& obstacles, Bend& bend) const;
		// Points that still touch something once bent, with everything growing from them. False if the ground is in the way.
		bool Stuck(const std::vector<std::uint8_t>& member, const Transform& transform, const Obstacles& obstacles, const Bend& bend, std::vector<std::uint8_t>& stuck) const;
		std::vector<Vec3> Centres() const;
		// Parts still rooted in the ground, going up from the base until the plant is out of it
		std::vector<std::uint8_t> Rooted(const Transform& transform, const Obstacles& obstacles) const;
		bool Covered(Vec3 p, const Transform& transform, const Obstacles& obstacles) const;  // has an object over it
		bool FindBend(std::uint32_t top, const std::vector<std::uint8_t>& member, const Transform& transform, const Obstacles& obstacles, Bend& bend) const;
		struct Piece { std::array<std::uint32_t, 3> v; std::uint32_t source, cell; };
		struct Grid { std::uint32_t first; int n; std::uint32_t At(int i, int j) const { return first + std::uint32_t(i * (2 * n + 3 - i) / 2 + j); } };
		struct Link { std::uint32_t to; float length; };
		struct Section { bool leaf{}, crown{}, loose{}; std::uint32_t entry{}; float buried{}; std::int32_t parent{ -1 }; float start{ 1e30f }, end{}, reach{}, low{ 1e30f }; std::vector<std::uint32_t> children; };

		void Subdivide(const std::vector<AlphaMap>& alphas);
		void DropTransparent();
		void Connect();
		void Measure();
		void FindPlants();
		void BuildSections();

		Settings settings;
		Mesh source;
		std::vector<AlphaMap> alphas;
		std::vector<Vertex> verts;               // render vertices of the pieces
		std::vector<std::uint32_t> point;        // render vertex -> welded point
		std::vector<Vec3> points;
		std::vector<Piece> pieces;
		std::vector<Piece> fringe;               // mostly transparent pieces: blade edges and specks
		std::vector<std::vector<Link>> links;
		std::vector<std::array<std::uint32_t, 2>> edges;
		std::vector<float> distance;             // along the plant, from the ground
		std::vector<std::uint32_t> previous;
		std::vector<std::uint32_t> section;
		std::vector<std::uint32_t> part;         // connected piece of mesh each point belongs to
		std::vector<std::uint32_t> plant;        // which separately rooted plant each point belongs to
		std::uint32_t plantCount{};
		std::vector<Grid> grids;                 // per source triangle: its split points in verts
		std::vector<std::uint8_t> floating;      // per piece of mesh: hangs in the air, touching nothing
		std::vector<float> buried;               // per piece: how deep a branch base sits in its parent
		std::vector<std::uint8_t> hangingLeaf;   // card joined to the plant rather than rooted
		std::vector<std::uint32_t> onward;       // per point: the section it leads into
		std::vector<Section> sections;
		Vec3 low, high;

		// Tissue of one plant meeting itself. Leaves touch their stems in the original mesh;
		// what counts is contact that bending would add.
		using Meeting = std::pair<std::uint32_t, std::uint32_t>;
		std::vector<Meeting> Meetings(const std::vector<Vec3>& placed, const std::vector<std::uint8_t>* member) const;
		std::vector<Vec3> feet, lowest, highest; // by plant
		std::vector<Meeting> native;             // section pairs that meet in the original
	};

	// Settles plants so that none crosses an object, the ground, or another plant. Where two
	// plants meet, both give way. Models must outlive the field.
	class Field
	{
	public:
		explicit Field(const Obstacles& a_world) : world(a_world) {}
		// sways: drawn as grass, so wind and characters move it. Other plants stand still.
		std::size_t Place(const PlantModel& model, const Transform& transform, bool sways = true);
		// Everything placed so far, in order. Earlier plants may have moved for later ones.
		std::vector<Result> Finish() const;
		int shared{};  // times two or more plants gave way to each other

	private:
		using Triangles = std::vector<std::array<Vec3, 3>>;
		struct Unit  // one separately rooted plant
		{
			std::uint32_t item{}, plant{};
			Transform seat;
			Vec3 shift, foot;
			bool moved{};
			Result result;
			Triangles tissue;
			std::vector<float> weights;
			float area{}, height{};
		};
		struct Item { const PlantModel* model; Transform transform; bool sways; std::vector<std::uint32_t> units; };
		static constexpr float Tile = 48;
		struct Bit { std::uint32_t unit, index; };
		std::vector<Bit> Near(Vec3 low, Vec3 high) const;
		void Fit(Unit& unit, const Triangles& others) const;
		void Settle(std::uint32_t unit);
		void Lift(std::uint32_t unit);
		void Add(std::uint32_t unit);
		std::pair<Vec3, Vec3> Room(const Unit& unit) const;
		const Obstacles& world;
		std::vector<Item> items;
		std::vector<Unit> units;
		std::map<std::pair<int, int>, std::vector<Bit>> tiles;
	};
}
