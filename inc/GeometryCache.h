#ifndef GeometryCache_GeometryCache_H
#define GeometryCache_GeometryCache_H

#include "helper.h"
#include "settingsCollection.h"

#include <array>

// OpenCascade includes
#include <gp_Vec2d.hxx>
#include <gp_Vec.hxx>
#include <TopoDS.hxx>

// container for mesh triangles
class MeshTriangle
{
private:
	/// the three points of the triangle (do not store any other larger vector)
	std::array<gp_Pnt, 3> points_ = {};
public:
	MeshTriangle(const std::array<gp_Pnt, 3>& points) { points_ = points; }
	/// return the three points of the triangle
	const std::array<gp_Pnt, 3>& getPoints() { return points_; }
};

struct GeometryFingerprint
{
	std::uint64_t hash_ = 14695981039346656037ULL;
	std::uint64_t sumPt_ = 0;

	GeometryFingerprint(const TopoDS_Shape& geom)
	{
		std::uint64_t sum = 0;
		std::uint64_t sum2 = 0;
		const double& precision_ = SettingsCollection::getInstance().linearTolerance();

		for (TopExp_Explorer expl(geom, TopAbs_VERTEX); expl.More(); expl.Next()) {
			gp_Pnt evalPoint = BRep_Tool::Pnt(TopoDS::Vertex(expl.Current()));

			const auto x = static_cast<std::int64_t>( std::llround(evalPoint.X() / precision_));
			const auto y = static_cast<std::int64_t>( std::llround(evalPoint.Y() / precision_));
			const auto z = static_cast<std::int64_t>( std::llround(evalPoint.Z() / precision_));

			std::uint64_t vertexHash = 14695981039346656037ULL;

			auto combine = [&vertexHash](std::uint64_t value)
			{
				vertexHash ^= value;
				vertexHash *= 1099511628211ULL;
			};

			combine(static_cast<std::uint64_t>(x));
			combine(static_cast<std::uint64_t>(y));
			combine(static_cast<std::uint64_t>(z));

			// Order-independent aggregation
			sum += vertexHash;
			sum2 += vertexHash * vertexHash;

			++sumPt_;
		}

		hash_ = sum ^ (sum2 + 0x9e3779b97f4a7c15ULL);
	}

	bool operator==(const GeometryFingerprint& other) const
	{
		return hash_ == other.hash_ &&
			sumPt_ == other.sumPt_;
	}
};

struct GeometryFingerprintHash
{
	size_t operator()(const GeometryFingerprint& f) const
	{
		size_t seed = 0;

		auto combine = [&seed](std::uint64_t value)
		{
			seed ^= std::hash<std::uint64_t>{}(value)+ 0x9e3779b9 + (seed << 6) + (seed >> 2);
		};

		combine(f.hash_);
		combine(f.sumPt_);

		return seed;
	}
};

class GeometryInstance
{
private:
	TopoDS_Shape geometryShape_;
	bgi::rtree<std::pair<bg::model::box<BoostPoint3D>, MeshTriangle>, bgi::rstar<25>> triangleIndex_;
	bool active_ = false;
public:
	GeometryInstance(const TopoDS_Shape& instanceShape) { geometryShape_ = instanceShape; }

	void init(const std::string& guid, bool forceSimple);

	const TopoDS_Shape& getGeo() const { return geometryShape_; }

	const bgi::rtree<std::pair<bg::model::box<BoostPoint3D>, MeshTriangle>, bgi::rstar<25>>* getTriangleIndex() const { return &triangleIndex_; }
};

class GeometryCacheItem
{
private:
	const IfcSchema::IfcProduct* productPtr_;
	GeometryInstance* instancedGeometryPtr_;
	bg::model::box<BoostPoint3D> boundingBox_;
	gp_Trsf transformation_;

public:
	GeometryCacheItem(const IfcSchema::IfcProduct* productPtr, GeometryInstance* instancedGeometryPtr, const gp_Trsf& transformation) :
		productPtr_(productPtr), instancedGeometryPtr_(instancedGeometryPtr), transformation_(transformation)
	{}

	void init();

	const IfcSchema::IfcProduct* getProduct() const { return productPtr_; }

	const bg::model::box<BoostPoint3D>& getBoundingBox() const { return boundingBox_; };

	TopoDS_Shape getGeo(bool transformed) const;

	const gp_Trsf& getTransformation() const { return transformation_; }

	const bgi::rtree<std::pair<bg::model::box<BoostPoint3D>, MeshTriangle>, bgi::rstar<25>>* getMeshIndexPtr() const { return instancedGeometryPtr_->getTriangleIndex(); }

	const GeometryInstance* getInstancePtr() const { return instancedGeometryPtr_; }
}; 

class GeometryCache {
private:
	std::unordered_map< GeometryFingerprint, GeometryInstance, GeometryFingerprintHash > geometryInstanceCache_;
	std::vector< GeometryCacheItem> geometryCacheList_ = {};
	// use size to check if init
	int size_ = 0;
public:

	void addItem(IfcGeom::BRepElement* brepElem, const gp_Trsf& objectTranslation, const double& gridRotation);

	int size() const { return geometryCacheList_.size(); }

	int instanceSize() const { return geometryInstanceCache_.size(); }

	const GeometryCacheItem& getItem(int indx) const;

	const GeometryCacheItem* getItemPtr(int indx);

	const std::vector<GeometryCacheItem>& getItems() const { return geometryCacheList_; }

	void initItem(int indx) { geometryCacheList_[indx].init(); }

	/// sort the items from beginIndx on by IFC instance id; the multithreaded geometry iterator returns them in completion order
	void sortItems(int beginIndx);
};

#endif // DATAMANAGER_DATAMANAGER_H
