#pragma once

#include "Octree.h"
#include "ofMain.h"
#include "ofxAssimpModelLoader.h"
#include "ofxGui.h"
#include <glm/gtx/intersect.hpp>

class ofApp : public ofBaseApp {

public:
	void setup();
	void update();
	void draw();

	void keyPressed(int key);
	void keyReleased(int key);
	void mouseMoved(int x, int y);
	void mouseDragged(int x, int y, int button);
	void mousePressed(int x, int y, int button);
	void mouseReleased(int x, int y, int button);
	void mouseEntered(int x, int y);
	void mouseExited(int x, int y);
	void windowResized(int w, int h);
	void dragEvent2(ofDragInfo dragInfo);
	void dragEvent(ofDragInfo dragInfo);
	void gotMessage(ofMessage msg);
	void drawAxis(ofVec3f);
	void initLightingAndMaterials();
	void savePicture();
	void toggleWireframeMode();
	void togglePointsDisplay();
	void toggleSelectTerrain();
	void setCameraTarget();
	void resetLander();
	bool mouseIntersectPlane(ofVec3f planePoint, ofVec3f planeNorm, ofVec3f & point);
	bool raySelectWithOctree(ofVec3f & pointRet);
	glm::vec3 getMousePointOnPlane(glm::vec3 p, glm::vec3 n);

	ofEasyCam cam;
	enum CameraMode {
		CAM_EASYCAM = 0,
		CAM_COWPOV
	};
	ofVec3f onboardOffset;
	CameraMode currentCam;
	ofEasyCam cowpovcam;
	ofxAssimpModelLoader mars, lander;
	ofxAssimpModelLoader money1,money2,money3;
	ofLight light;
	Box boundingBox, landerBounds;
	Box testBox;
	vector<Box> colBoxList;
	bool bLanderSelected = false;
	Octree octree;
	TreeNode selectedNode;
	glm::vec3 mouseDownPos, mouseLastPos;
	bool bInDrag = false;

	ofxIntSlider numLevels;
	ofxFloatSlider bgmvol;
	ofxPanel gui;

	bool bAltKeyDown;
	bool bCtrlKeyDown;
	bool bWireframe;
	bool bDisplayPoints;
	bool bPointSelected;
	bool bHide;
	bool pointSelected = false;
	bool bDisplayLeafNodes = false;
	bool bDisplayOctree = false;
	bool bDisplayBBoxes = false;
	ofImage backgroundImage;
	bool bLanderLoaded;
	bool bTerrainSelected;

	ofVec3f selectedPoint;
	ofVec3f intersectPoint;

	vector<Box> bboxList;
	vector<ofColor> levelColors;

	const float selectionRange = 4.0;

	// Feature 5: Collision Resolution
	bool bCollisionResolution;
	ofVec3f lastValidPosition;
	ofVec3f collisionNormal;
	bool bInCollision;
	int collisionBoxCount;
	ofVec3f getAverageNormalFromCollision();
	
	// Improved collision detection
	ofVec3f landerVelocity;
	ofVec3f lastLanderPosition;
	float collisionForce;
	float crashThreshold;
	bool bCrashed;
	void applyImpulseResponse();
	float calculateCollisionForce();

	// Feature 6: Timing Information
	bool bTimingInfo;
	ofxToggle timingToggle;
	float lastTreeBuildTime;
	float lastRaySearchTime;
	
	int glassMeshIndex = 0;
	
	float landerAltitude;
	float smoothedAltitude;
	float altitudeSmoothingFactor;
	bool hasAltitudeHit;
	float computeAltitude();
	
	ofSoundPlayer bgm;
};
