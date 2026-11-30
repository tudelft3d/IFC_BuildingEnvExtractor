#include "helper.h"
#include "DataManager.h"
#include "settingsCollection.h"
#include "voxel.h"
#include "voxelGrid.h"
#include "fileWriter.h"

#include <chrono>
#include <CJToKernel.h>

#include <TopoDS.hxx>

#include <boost/log/core.hpp>
#include <boost/log/trivial.hpp>

#include <vector>
#include <tuple>


#ifndef CJGEOCREATOR_CJGEOCREATOR_H
#define CJGEOCREATOR_CJGEOCREATOR_H

class CJGeoCreator {
private:
	typedef std::pair<BoostBox3D, TopoDS_Face> BoxFacePair;

	// container with source data required for geo creation of a single building
	class BuildingSurfaceCollection {
	private:
		// roof collection list
		std::vector<RCollection> roofFacesRCollection_;
		// the roof outline in a single surface at z=0
		TopoDS_Face roofOutline_;

		// the footprint in a single surface at z=0
		std::vector<TopoDS_Face> footPrintList_;

	public:
		void addRoof(const RCollection& theRoof) { roofFacesRCollection_.emplace_back(theRoof); }
		const std::vector<RCollection> getRoof() const { return roofFacesRCollection_; }
		void setRoof(const std::vector<RCollection>& theRoofList) { roofFacesRCollection_ = theRoofList; }
		void setRoofOutline(const TopoDS_Face& theOutline) { roofOutline_ = theOutline; }
		const TopoDS_Face getRoofOutline() const { return roofOutline_; }
		void setFootPrint(const std::vector<TopoDS_Face>& theFootPrintList) { footPrintList_ = theFootPrintList; }
		void addFootPrint(const TopoDS_Face& theFootPrint) { footPrintList_.emplace_back(theFootPrint); }
		const std::vector<TopoDS_Face> getFootPrintList() const { return footPrintList_; }
	};

	// building geo data per building
	std::vector<BuildingSurfaceCollection> buildingSurfaceDataList_;

	// the outline of the BAG shape based on the IfcSpace BOV objects
	std::vector<TopoDS_Face> BAGoutline_;

	// default spatial index tree depth
	static const int treeDepth_ = 25;
	std::unique_ptr<VoxelGrid> voxelGrid_ = nullptr;

	// flags representing the eval state of the creator
	bool hasTopFaces_ = false;
	bool hasFootprints_ = false;
	bool hasGeoBase_ = false;

	// surface collecting code

	bool finishedLoD02_ = false;
	bool finishedLoD03_ = false;
	bool finishedLoD12_ = false;
	bool finishedLoD13_ = false;
	bool finishedLoD22_ = false;
	bool finishedLoD32_ = false;
	bool finishedLoDb0_ = false;
	bool finishedLoDc1_ = false;
	bool finishedLoDc2_ = false;
	bool finishedLoDd1_ = false;
	bool finishedLoDd2_ = false;
	bool finishedLoD40_ = false;
	bool finishedLoD41_ = false;
	bool finishedLoD42_ = false;
	bool finishedLoD50_ = false;


	// list collects the faces from the LoD03 creation to base LoD13 output on
	std::vector<std::vector<TopoDS_Face>> LoD03RoofFaces_;
	// list collects the faces from the LoD04 creation to base LoD22 output on
	std::vector<std::vector<TopoDS_Face>> LoD04RoofFaces_;
	// list collects the lod02 plates per lvl
	std::map<double, std::vector<TopoDS_Face>> LoD02Plates_;
	// list collects the lod03 plates per lvl
	std::map<double, std::vector<TopoDS_Face>> LoD03Plates_;
	// list collects the lod03 plates per lvl
	std::map<double, std::vector<TopoDS_Face>> LoD03ExtriorHFaces_;
	// list collects the lode1 surfaces and their product ptr
	std::vector<std::pair<TopoDS_Face, const IfcSchema::IfcProduct*>> LoDE1Faces_;
	// list collects the storey city Pointers
	std::vector<CJT::CityObject> storeyObjects_;
	// list collects the objects that are external according to the raycasting process
	std::vector<int> externalValueList_;

	/// list that collects the LoD0.2 interior copy shapes for DXF and/or OBJ output
	std::vector<std::pair<TopoDS_Shape, FileWriter::storageObject>> LoD02Interior_;
	/// list that collects the LoD0.3 interior copy shapes for DXF and/or OBJ output
	std::vector<std::pair<TopoDS_Shape, FileWriter::storageObject>> LoD03Interior_;
	/// list that collects the LoD1.2 interior copy shapes for DXF and/or OBJ output
	std::vector<std::pair<TopoDS_Shape, FileWriter::storageObject>> LoD12Interior_;
	/// list that collects the LoD2.2 interior copy shapes for DXF and/or OBJ output
	std::vector<std::pair<TopoDS_Shape, FileWriter::storageObject>> LoD22Interior_;	
	/// list that collects the LoD2.2 interior copy shapes for DXF and/or OBJ output
	std::vector<std::pair<TopoDS_Shape, FileWriter::storageObject>> LoD32Interior_;	
	/// list that collects the LoD5.0 interior copy shapes for DXF and/or OBJ output
	std::vector<std::pair<TopoDS_Shape, FileWriter::storageObject>> LoD50Interior_;


	// check if the surfaces that are stored can be discarded.
	void garbageCollection();

	// grouping original geo code

	/// fetches all the footprint surfaces from the buildingSurfaceDataList
	std::vector<TopoDS_Face> getFootPrintList();
	/// fetches all the roofOutline surfaces from the buildingSurfaceDataList
	std::vector<TopoDS_Face> getFootRoofOutlineList();
	/// checks if all the buildingSurfaceDataList entries have a valid footprint
	bool hasFootprints();
	/// checks if all the buildingSurfaceDataList entries have a valid roofoutlines
	bool hasRoofOutlines();

	// divides the projected footprints over the seperate buildings
	std::vector<BuildingSurfaceCollection> sortRoofStructures(const std::vector<TopoDS_Face>& roofOutlines, const std::vector<RCollection>& rCollectionList);

	// returns true if the area and normal z dir are significant for the evaluation
	bool useFace(const TopoDS_Face& face, gp_Pnt* centerPoint = nullptr);

	// roof surface detection and cleaning code

	void constructTriangleIndx(const std::vector <SurfaceGridPair>& surfacePairList, bgi::rtree<std::pair<BoostBox3D, int>, bgi::rstar<25>>& triangleIndx, std::vector<Triangle>& triangleList);

	/// @brief get the top geometry objects of the model
	std::vector<TopoDS_Shape> getTopObjects(DataManager* h);
	/// get top objects by projecting the top voxel grid in beams downwards
	std::vector<TopoDS_Shape> beamProjection(DataManager* h);
	// culls dub shapes based on mass and area
	std::vector<TopoDS_Shape> getUniqueShapedObjects(const std::vector<TopoDS_Shape>& topObjectList); //TODO: move to helper?
	/// @brief reduce the surfaces of an object for roof extraction by z-ray casting on itself
	void reduceSurfaces(
		const std::vector<TopoDS_Shape>& inputShapes,
		bgi::rtree<Value, bgi::rstar<treeDepth_>>* shapeIdx,
		std::vector<SurfaceGridPair>& shapeList
	);
	/// @brief reduce the surfaces of an object for roof extraction by z-ray casting on itself (sublist)
	void reduceSurface(
		const std::vector<TopoDS_Shape>& inputShapes,
		std::mutex& processMutex,
		std::mutex& listMutex,
		bgi::rtree<Value, bgi::rstar<treeDepth_>>* shapeIdx,
		std::vector<SurfaceGridPair>& shapeList,
		int& counter
	);
	/// @brief reduce the surfaces in the facelist for roof extraction by z-ray casting on itself and others
	std::vector<SurfaceGridPair> FinefilterSurfaces(std::vector<SurfaceGridPair>& shapeList);

	void FinefilterSurface(
		const std::vector<SurfaceGridPair>& shapeList,
		const bgi::rtree<std::pair<BoostBox3D, int>, bgi::rstar<25>>& triangleIndx,
		const std::vector<Triangle>& triangleList,
		std::mutex& processMutex,
		std::mutex& listMutex,
		std::vector<SurfaceGridPair>& fineFilteredShapeList,
		int& counter
	);
	/// @brief get the surfaces that are not covered by other surfaces within the objects 
	std::vector<SurfaceGridPair> getObjectTopSurfaces(const TopoDS_Shape& shape);
	// merges roof representations that are near eachother
	std::vector<RCollection> mergeRoofSurfaces(std::vector<SurfaceGridPair>& Collection);
	/// returns visible surfaces from the top
	std::vector<TopoDS_Face> getVisTopSurfaces(const std::vector<TopoDS_Face>& faceIdx, double lowestZ, const std::vector<TopoDS_Face>& bufferSurfaceList = {});
	// trims the roof surfaces to the underlying footprint
	std::vector<TopoDS_Face> trimFacesToFootprint(const std::vector<TopoDS_Face>& roofFaces, const std::vector<TopoDS_Face>& footprintFaceList);
	// splits the roof surfaces to the underlying footprint
	void splitFacesToFootprint(std::vector<TopoDS_Face>& outRoofFaces, std::vector<TopoDS_Face>& outOverhangFaces, const std::vector<TopoDS_Face>& roofFaces, const std::vector<TopoDS_Face>& footprintFaceList);

	// storey generation code

	/// adds a storey object to the city object
	void make2DStorey(std::mutex& storeyMutex, DataManager* h, CJT::Kernel* kernel, CJT::CityObject& storeyCityObject, std::vector<std::pair<TopoDS_Shape, FileWriter::storageObject>>& copyGeoList, std::map<std::string, int>& progressMap, int unitScale, bool is03);
	/// give user updates about the state of storey creation
	void monitorStoreys(std::mutex& storeyMutex, std::map<std::string, int>& progressMap, int totalProcesses);

	/// create the roof outline at z=0 based on the flattened roof surface representations
	std::vector<TopoDS_Face> createRoofOutline(const std::vector<SurfaceGridPair>& rCollectionList);

	void makeFloorSection(std::vector<TopoDS_Face>& facesOut, DataManager* h, double sectionHeight);

	void makeFloorSectionComplex(bool horizontalSection, std::vector<TopoDS_Face>& intFacesOut, std::vector<TopoDS_Face>& extFacesOut, DataManager* h, double sectionHeight, const std::vector<IfcSchema::IfcBuildingStorey*>& buildingStoreyObjectList);

	//eliminates the inner voids of a face based on the voxelgrid
	TopoDS_Face eleminateInnerVoids(const TopoDS_Face& theFace);

	// create list of faces by cutting objects at the floor lvl
	std::vector<TopoDS_Face> section2Faces(const std::vector<Value>& productLookupValues, DataManager* h, double cutlvl);
	// create list of faces by cutting objects at the floor lvl
	template <typename T>
	std::vector<TopoDS_Face> section2Faces(const std::vector<T>& shapes, double cutlvl);
	// split the input faces list over interior and exterior horizontal faces based on the voxels
	void SplitInAndOuterHFaces(const std::vector<TopoDS_Face>& inputFaces, std::vector<TopoDS_Face>& innerFaces, std::vector<TopoDS_Face>& outerFaces);
	// split the input shape over interior and exterior horizontal faces based on the voxels
	void SplitInAndOuterHFaces(const TopoDS_Shape& inputFaces, std::vector<TopoDS_Face>& innerFaces, std::vector<TopoDS_Face>& outerFaces);
	
	// face extruding code
	
	/// create a solid extrusion from the projected roofoutline
	std::vector<TopoDS_Shape> computePrisms(const std::vector<TopoDS_Face>& inputFaceList, double lowestZ, bool preFilter = true, const std::vector<TopoDS_Face>& bufferSurfaceList = {});
	// extrudes shape downwards and caps it on the splitting face
	TopoDS_Solid extrudeFace(const TopoDS_Face& evalFace, bool downwards,  double splittingFaceHeight = 0);
	/// splits the surfaces with extruded solid copies and returns the ones visible from the top
	std::vector<TopoDS_Face> getSplitTopFaces(const std::vector<TopoDS_Face>& inputFaceList, double lowestZ, const std::vector<TopoDS_Face>& bufferSurfaceList = {}, bool isFlat = false);
	/// splits the surfaces with extruded solid copies
	std::vector<TopoDS_Face> getSplitFaces(
		const std::vector<TopoDS_Face>& inputFaceList,
		bgi::rtree<std::pair<BoostBox3D, TopoDS_Face>, bgi::rstar<25>> cuttingFaceIdx
	);

	/// splits the surfaces with extruded solid copies
	void getSplitFaces(
		std::vector<TopoDS_Face>& outFaceList,
		std::mutex& listMutex,
		const std::vector<TopoDS_Face>& inputFaceList,
		bgi::rtree<std::pair<BoostBox3D, TopoDS_Face>, bgi::rstar<25>> cuttingFaceIdx
	);


	// generic shape simplification code

	/// remove redundant edges and faces from a solid shape
	TopoDS_Shape simplefySolid(const TopoDS_Shape& solidShape, bool evalOverlap = false);
	/// remove redundant edges and faces from a group of faces assisted with the normal direction of the faces
	template<typename T>
	std::vector<T> simplefyFacePool(const std::vector<T>& surfaceList, const std::vector<gp_Dir>& normalList, bool evalOverlap = false);
	/// creates an index populated with unique faces
	bgi::rtree<std::pair<BoostBox3D, TopoDS_Face>, bgi::rstar<treeDepth_>> indexUniqueFaces(const bgi::rtree<std::pair<BoostBox3D, TopoDS_Face>, bgi::rstar<treeDepth_>>& faceIndx);
	
	/// attempts to merge faces into one big face
	TopoDS_Face mergeFaces(const std::vector<TopoDS_Face>& mergeFaces); //TODO: check 1 face output

	/// create spatial index for voxels and lookup
	void populateVoxelIndex(
		bgi::rtree<std::pair<BoostBox3D, int>, bgi::rstar<25>>* voxelIndex,
		const std::vector<int>& exteriorVoxels
	);

	// voxel shape related code

	// creates shape represnatation based on the voxels
	TopoDS_Shape voxels2Shape(int roomNum, std::vector<int>* typeList = nullptr);

	// approximate the area of a room base on the voxelshape (Only works with full voxelization)
	void processDirectionalFaces(int direction, int roomNum, std::mutex& faceListMutex, std::vector<std::pair<TopoDS_Face, CJObjectID>>& collectionList);

	void makeVRoom(
		DataManager* h, 
		CJT::Kernel* kernel, 
		std::vector<CJT::CityObject>& storeyCityObjects, 
		std::vector<CJT::CityObject>& roomCityObjects, 
		int startIdx,
		int endIdx,
		std::mutex& roomListMutex,
		int unitScale);

	// LoD32 related code
	template <typename T>
	std::vector<std::pair<T, const IfcSchema::IfcProduct*>> getE1Objects(
		DataManager* h,
		int unitScale,
		const std::vector<Value>& productLookupValues,
		const bgi::rtree<std::pair<BoostBox3D, int>, bgi::rstar<25>>& voxelIdx);

	template <typename T>
	std::vector<std::pair<T, const IfcSchema::IfcProduct*>> getE1Objects2(
		DataManager* h,
		int unitScale, 
		const std::vector<int>& productLookupValues,
		const bgi::rtree<std::pair<BoostBox3D, int>, bgi::rstar<25>>& voxelIdx);

	// get the outer surface by raycasting against exterior voxels
	template<typename T>
	void getOuterRayObjects(
		std::vector<std::pair<T, const IfcSchema::IfcProduct*>>& outerSurfacePairList,
		const std::vector<int>& totalValueObjectList,
		const std::vector<int>& scoreList,
		DataManager* h,
		const bgi::rtree<std::pair<BoostBox3D, TopoDS_Face>, bgi::rstar<25>>& faceIdx,
		const bgi::rtree<std::pair<BoostBox3D, int>, bgi::rstar<25>>& voxelIndex);

	// get the outer surface by raycasting against exterior voxels (subprocess)
	template<typename T>
	void getOuterRayObjects(
		std::vector<std::pair<T, const IfcSchema::IfcProduct*>>& outerSurfacePairList,
		const std::vector<int>& valueObjectList,
		int& processedObject,
		std::mutex& processedObjectmutex,
		std::mutex& listmutex,
		DataManager* h,
		const bgi::rtree<std::pair<BoostBox3D, TopoDS_Face>, bgi::rstar<25>>& faceIdx,
		const bgi::rtree<std::pair<BoostBox3D, int>, bgi::rstar<25>>& voxelIndex);

	bool surfaceGridVisibilityTest(
		const std::vector<gp_Pnt>& surfaceGridList,
		const TopoDS_Face& currentFace,
		double searchBuffer,
		double voxelSize,
		const bgi::rtree<std::pair<BoostBox3D, TopoDS_Face>, bgi::rstar<25>>& faceIdx,
		const bgi::rtree<std::pair<BoostBox3D, int>, bgi::rstar<25>>& voxelIndex);

	/// trims the surfaces that are left from the outer ray detection for lod32
	void splitOuterSurfaces(
		std::vector<std::pair<TopoDS_Face, const IfcSchema::IfcProduct*>>& splittedFacesOut,
		std::vector<std::pair<TopoDS_Face, const IfcSchema::IfcProduct*>>& untouchedFacesOut,
		const std::vector<std::pair<TopoDS_Face, const IfcSchema::IfcProduct*>>& outerSurfacePairList);

	/// trims the surfaces that are left from the outer ray detection for lod32 (subprocess)
	void splitOuterSurfaces(
		std::vector<std::pair<TopoDS_Face, const IfcSchema::IfcProduct*>>& splittedFacesOut,
		std::mutex& splittedListMutex,
		std::vector<std::pair<TopoDS_Face, const IfcSchema::IfcProduct*>>& untouchedFacesOut,
		std::mutex& untouchedListMutex,
		int& totalObjectsProcessed,
		std::mutex& totalObjectsProcessedMutex,
		const bgi::rtree<std::pair<BoostBox3D, TopoDS_Face>, bgi::rstar<25>>& faceIndx,
		const std::vector<std::pair<TopoDS_Face,const IfcSchema::IfcProduct*>>& outerSurfacePairList);

	// get the outer surface by raycasting against exterior voxels from a single point on surface
	void simpleRaySurfaceCast(
		std::vector<std::pair<TopoDS_Face, const IfcSchema::IfcProduct*>>& outList,
		const std::vector<std::pair<TopoDS_Face, const IfcSchema::IfcProduct*>>& surfaceList,
		const bgi::rtree<std::pair<BoostBox3D, int>, bgi::rstar<25>>& voxelIndex,
		const bgi::rtree<std::pair<BoostBox3D, TopoDS_Face>, bgi::rstar<25>>& surfaceIndx);

	void setLoD32SurfaceAttributes(std::vector<nlohmann::json>& outSurfaceTypeCollection, std::vector<int>& outTypeValueList, const std::vector<std::pair<TopoDS_Face, const IfcSchema::IfcProduct*>>& surfacePairList, DataManager* h);

	// query result cleaning code

	/// remove dublicate values from valueList
	std::vector<Value> makeUniqueValueList(const std::vector<Value>& valueList);
	//gets the unqiue products that intersect with the voxelList
	std::vector<int> getUniqueProductValues(const std::vector<int>& voxelList);

	// CityJSON object related code

	// creates and binds the semantic surface data for the input geo data shape and cjt geo object
	void createSemanticData(CJT::GeoObject* geoObject, const TopoDS_Shape& geometryShape, bool isExterior = true);
	// binds the semantic surface data for the input geo data shape and cjt geo object
	void populateSurfaceData(CJT::GeoObject* geoObject, const std::vector<int>& SurfaceIndxDataList, bool isExterior = true);
	// generates default CJ object that represents a room, used for voxel rooms if no room objects are present
	CJT::CityObject createDefaultRoomObject(std::vector<CJT::CityObject>& storeyCityObjects, int roomNum, double lowestZ);
	/// finds the best match of storey object based on the base Z height of an object
	CJT::CityObject* getMatchingStoreyObject(std::vector<CJT::CityObject>& storeyCityObjects, double lowestZ);

	// other code

	std::vector<IfcSchema::IfcBuildingStorey*> fetchStoreyObjects(DataManager* h, const std::vector<std::string>& storeyGuidList);

	// fetches the room related data from the ifc model
	std::vector<CJT::CityObject*> fetchRoomObject(DataManager* h, std::vector<CJT::CityObject>& roomCityObjects, int roomNum);

	// extruded storey code
	void extrudeStoreyGeometry(
		bool refine,
		bool useTopHeight,
		DataManager* h, 
		const std::map<double, std::vector<TopoDS_Face>>& inHorizontalStoreyPlates, 
		std::vector<TopoDS_Face>& outVerticalextFaces, 
		std::map<double, std::vector<TopoDS_Face>>& outHorizontalStoreyFaces
	);

	std::vector<TopoDS_Face> TrimHStoreyFaces(const bgi::rtree<std::pair<BoostBox3D, TopoDS_Face>, bgi::rstar<treeDepth_>>& horizontalFaceIndex);

	// splits surfaces by projecting them and the tools flat to the cplane. After splitting te turning face list is projected to the original plane
	std::vector<TopoDS_Face> projectionSplitting(const std::vector<TopoDS_Face>& inputFaceList, const bgi::rtree<std::pair<BoostBox3D, TopoDS_Face>, bgi::rstar<25>>& faceIdx);
	// splits surfaces by projecting them and the tools flat to the cplane. After splitting te turning face list is projected to the original plane
	void projectionSplitting(const std::vector<TopoDS_Face>& inputFaceList, const bgi::rtree<std::pair<BoostBox3D, TopoDS_Face>, bgi::rstar<25>>& faceIdx, std::mutex& processMutex, std::vector<TopoDS_Face>& splitFaceListOut);

	// splits surfaces by actual intersection between surfaces
	std::vector<TopoDS_Face> intersectionSplitting(const std::vector<TopoDS_Face>& inputFaceList, const bgi::rtree<std::pair<BoostBox3D, TopoDS_Face>, bgi::rstar<25>>& faceIdx);
	// splits surfaces by projecting them and the tools flat to the cplane. After splitting te turning face list is projected to the original plane
	void intersectionSplitting(const std::vector<TopoDS_Face>& inputFaceList, const bgi::rtree<std::pair<BoostBox3D, TopoDS_Face>, bgi::rstar<25>>& faceIdx, std::mutex& processMutex, std::vector<TopoDS_Face>& splitFaceListOut);

	/// generates a sublist of LoDe.0 objects
	void valueToGeoObject(
		DataManager* h,
		CJT::Kernel* kernel, 
		const std::vector<Value>& valueList, 
		const gp_Trsf& localTrans,
		bool filterIsExternal,
		std::mutex& listMutex,
		std::mutex& countMutex,
		int& totalObjectsProcessed, 
		std::vector<CJT::GeoObject>& geoObjectListOut, 
		std::vector<std::pair<TopoDS_Shape, FileWriter::storageObject>>& collectionShapeOut,
		const int num);

	void productToGeoObject(
		DataManager* h,
		CJT::Kernel* kernel,
		const std::vector < std::pair<TopoDS_Shape, const IfcSchema::IfcProduct*>>& shapeProductPairList,
		const gp_Trsf& localTrans,
		bool filterIsExternal,
		std::mutex& listMutex,
		std::mutex& countMutex,
		int& totalObjectsProcessed,
		std::vector<CJT::GeoObject>& geoObjectListOut,
		std::vector<std::pair<TopoDS_Shape, FileWriter::storageObject>>& collectionShapeOut,
		const int num);

	void brepIFcElemToGeoObject2(
		DataManager* h,
		CJT::Kernel* cjtKernel,
		std::mutex& poolMutex,
		std::vector<std::pair<const IfcSchema::IfcProduct*, TopoDS_Shape>>& shapePool,
		const std::string& LoDnr,
		std::mutex& listMutex,
		std::set<std::string>& uniqueKeySet,
		std::vector< CJT::GeoObject>& geoObjectListOut,
		std::vector<std::pair<TopoDS_Shape, FileWriter::storageObject>>& collectionShapeOut,
		bool& terminate
	);


	void brepIFcElemToGeoObject(DataManager* h, CJT::Kernel* cjtKernel, std::vector< CJT::GeoObject>& geoObjectList, std::vector<std::pair<TopoDS_Shape, FileWriter::storageObject>>& collectionShape);

	void brepIFcElemToGeoObject(
		DataManager* h, 
		CJT::Kernel* cjtKernel,
		const std::vector<std::pair<const IfcSchema::IfcProduct*, TopoDS_Shape>>& brepElemList,
		std::vector<std::pair<const IfcSchema::IfcProduct*, TopoDS_Shape>>::const_iterator startIdx,
		std::vector<std::pair<const IfcSchema::IfcProduct*, TopoDS_Shape>>::const_iterator endIdx,
		std::mutex& countMutex, int& counter,
		std::mutex& listMutex, 
		const std::string& LoDnr,
		std::set<std::string>& uniqueKeySet,
		std::vector< CJT::GeoObject>& geoObjectList,
		std::vector<std::pair<TopoDS_Shape, FileWriter::storageObject>>& collectionShape
	);

public:
	explicit CJGeoCreator() {};
	explicit CJGeoCreator(DataManager* h, double vSize);

	void init(DataManager* h, double vSize);

	/// computes and internalizes the data that is required to do the basic city scale output
	void initializeBasic(DataManager* h);

	/// computes and internalizes the data that is required to do footprint related city scale output
	void makeFootprint(DataManager* h);

	/// generates the empty storey objects for the ifc storeys in a file
	std::vector<CJT::CityObject> makeStoreyObjects(DataManager* h);
	/// returns the storey objects that are stored in the creator
	std::vector<std::shared_ptr<CJT::CityObject>> getStoreyObjects(DataManager* h);

	/// generates the empty room objects for the ifc storeys in a file
	std::vector<CJT::CityObject> makeRoomObjects(DataManager* h, std::vector<CJT::CityObject>& cityStoreyObjects);
	/// generates a list of cityobjects with LoD0.2/1.2/2.2 faces if required by the input settings 
	void makeSimpleLodRooms(DataManager* h, CJT::Kernel* kernel, std::vector<CJT::CityObject>& roomCityObjects, int unitScale);
	
	/// adds a storey object to the city object
	void make2DStoreys(DataManager* h, CJT::Kernel* kernel, std::vector<CJT::CityObject>& storeyCityObjects, int unitScale, bool is03, bool output = true);

	/// generates an LoD0.0 object
	std::vector< CJT::GeoObject> makeLoD00(DataManager* h, CJT::Kernel* kernel, int unitScale);
	/// generates a list of LoD0.2 objects
	std::vector< CJT::GeoObject>  makeLoD02(DataManager* h, CJT::Kernel* kernel, int unitScale);
	/// generates a list of LoD0.3 roof faces
	std::vector<std::vector<TopoDS_Face>> makeRoofFaces(DataManager* h, int unitScale, bool useFlatFaces, bool footprintBased = false);
	/// generates a list of LoD0.3 objects
	std::vector< CJT::GeoObject> makeLoD03(DataManager* h, CJT::Kernel* kernel, int unitScale);
	/// generates a list of LoD0.4 objects
	std::vector< CJT::GeoObject> makeLoD04(DataManager* h, CJT::Kernel* kernel, int unitScale);
	/// generates an LoD1.0 object
	CJT::GeoObject makeLoD10(DataManager* h, CJT::Kernel* kernel, int unitScale);
	/// generates a list of LoD1.2 objects
	std::vector< CJT::GeoObject> makeLoD12(DataManager* h, CJT::Kernel* kernel, int unitScale);
	/// generates a list of LoD1.3 objects
	std::vector< CJT::GeoObject> makeLoD13(DataManager* h, CJT::Kernel* kernel, int unitScale);
	/// generates a list of LoD2.2 objects
	std::vector< CJT::GeoObject> makeLoD22(DataManager* h, CJT::Kernel* kernel, int unitScale);
	/// generates a list of LoDb.0 objects
	std::vector< CJT::GeoObject> makeLoDb0(DataManager* h, CJT::Kernel* kernel, int unitScale);
	/// generates a list of LoDc.1 objects
	std::vector< CJT::GeoObject> makeLoDc1(DataManager* h, CJT::Kernel* kernel, int unitScale);
	/// generates a list of LoDc.2 objects
	std::vector< CJT::GeoObject> makeLoDc2(DataManager* h, CJT::Kernel* kernel, int unitScale);
	/// generates a list of LoDd.1 objects
	std::vector< CJT::GeoObject> makeLoDd1(DataManager* h, CJT::Kernel* kernel, int unitScale);
	/// generates a list of LoDd.2 objects
	std::vector< CJT::GeoObject> makeLoDd2(DataManager* h, CJT::Kernel* kernel, int unitScale);
	/// generates a list of LoDe4.0 objects
	std::vector< CJT::GeoObject> makeLoD40(DataManager* h, CJT::Kernel* kernel, int unitScale);
	/// generates a list of LoDe4.1 objects
	std::vector< CJT::GeoObject> makeLoD41(DataManager* h, CJT::Kernel* kernel, int unitScale);
	/// generates a list of LoDe4.2 objects
	std::vector< CJT::GeoObject> makeLoD42(DataManager* h, CJT::Kernel* kernel, int unitScale);
	/// generates a list of LoDe.1 objects
	std::vector< CJT::GeoObject> makeLoDe1(DataManager* h, CJT::Kernel* kernel, int unitScale);
	/// generates a list of LoD3.2 objects
	std::vector< CJT::GeoObject> makeLoD32(DataManager* h, CJT::Kernel* kernel, int unitScale);
	void makeComplexLoDRooms(DataManager* h, CJT::Kernel* kernel, std::vector<CJT::CityObject>& roomCityObjects, int unitScale);
	/// generates a list of voxelized objects
	std::vector< CJT::GeoObject> makeV(DataManager* h, CJT::Kernel* kernel, int unitScale);
	void makeVRooms(DataManager* h, CJT::Kernel* kernel, std::vector<CJT::CityObject>& storeyCityObjects, std::vector<CJT::CityObject>& roomCityObjects, int unitScale);
	/// generates a list of the site and its outline
	std::vector<CJT::CityObject> makeSite(DataManager* h, CJT::Kernel* kernel, int unitScale);

	/// computes data related to the voxel shape such as volume and shell area of the outer shell
	void extractOuterVoxelSummary(CJT::CityObject* shellObject, DataManager* h, double footprintHeight, double geoRot);
	/// computes data related to the voxel shape such as volume and shell area of the inner shell
	void extractInnerVoxelSummary(CJT::CityObject* shellObject, DataManager* h);

};
#endif // CJGEOCREATOR_CJGEOCREATOR_H

