
//--------------------------------------------------------------
//
//  Kevin M. Smith
//
//  Octree Test - startup scene
//
//
//  Student Name:   < Your Name goes Here >
//  Date: <date of last version>

#include "ofApp.h"
#include "ofxAssimpModelLoader.h"
#include "Util.h"

#include <limits>

//--------------------------------------------------------------
// setup scene, lighting, state and load geometry
//
void ofApp::setup() {
	bWireframe = false;
	bDisplayPoints = false;
	bAltKeyDown = false;
	bCtrlKeyDown = false;
	bLanderLoaded = false;
	bTerrainSelected = true;

	bCollisionResolution = false;
	bInCollision = false;
	collisionBoxCount = 0;
	lastValidPosition = ofVec3f(0, 0, 0);
	collisionNormal = ofVec3f(0, 1, 0);
	
	// Initialize improved collision detection variables
	landerVelocity = ofVec3f(0, 0, 0);
	lastLanderPosition = ofVec3f(0, 0, 0);
	collisionForce = 0.0f;
	crashThreshold = 5.0f; // Excessive force threshold for crash
	bCrashed = false;
	
	backgroundImage.load("images/sky.jpg");
	bTimingInfo = false;
	lastTreeBuildTime = 0;
	lastRaySearchTime = 0;
	
	// Initialize altitude smoothing
	smoothedAltitude = 0.0f;
	altitudeSmoothingFactor = 0.2f; // Lower = more smoothing
	
	//	ofSetWindowShape(1024, 768);
	cam.setDistance(20);
	cam.setNearClip(.1);
	cam.setFov(75); // approx equivalent to 28mm in 35mm format
	ofSetVerticalSync(true);
	cam.disableMouseInput();
	
	onboardOffset.set(0.0f, 2.0f, 0.0f);
	cowpovcam.setNearClip(0.1f);
	cowpovcam.setFarClip(2000.0f);
	
	ofEnableSmoothing();
	ofEnableDepthTest();

	levelColors.push_back(ofColor::red);
	levelColors.push_back(ofColor::green);
	levelColors.push_back(ofColor::blue);
	levelColors.push_back(ofColor::yellow);
	levelColors.push_back(ofColor::cyan);
	levelColors.push_back(ofColor::magenta);
	levelColors.push_back(ofColor::orange);
	levelColors.push_back(ofColor::purple);
	levelColors.push_back(ofColor::pink);
	levelColors.push_back(ofColor::lime);

	// setup rudimentary lighting
	//
	initLightingAndMaterials();

	mars.loadModel("geo/finalterrain.obj");
	money1.loadModel("moneybag/moneybag.fbx");
	money2.loadModel("moneybag/moneybag.fbx");
	money3.loadModel("moneybag/moneybag.fbx");
	money1.setScaleNormalization(false);
		money2.setScaleNormalization(false);
		money3.setScaleNormalization(false);

		money1.setScale(0.01, 0.01, 0.01);
	money2.setScale(0.01, 0.01, 0.01);
	money3.setScale(0.01, 0.01, 0.01);

	money1.setPosition(10, 0.6, 0);
		money2.setPosition( 3, -10, -25);
		money3.setPosition( -11, 1.5,  9.5);

	mars.setScaleNormalization(false);

	// create sliders for testing
	//
	gui.setup();
	gui.add(numLevels.setup("Number of Octree Levels", 1, 1, 10));
	gui.add(bgmvol.setup("Background Music Volume",0.1,0.0,1.0));
	gui.add(timingToggle.setup("Timing Info", false));
	gui.setPosition(ofGetWidth() - gui.getWidth() - 10, 10);
	bHide = false;
	gui.minimize();

	float startTime = ofGetElapsedTimeMillis();
	octree.create(mars.getMesh(0), 20);
	float endTime = ofGetElapsedTimeMillis();
	lastTreeBuildTime = endTime - startTime;

	cout << "Number of Verts: " << mars.getMesh(0).getNumVertices() << endl;

	if (bTimingInfo) {
		cout << "Octree Build Time: " << lastTreeBuildTime << " ms" << endl;
	}

	testBox = Box(Vector3(3, 3, 0), Vector3(5, 5, 2));
	
	bgm.load("audio/invaders.wav");
	bgm.setLoop(true);
	bgm.setVolume(bgmvol);
	bgm.play();
}

//--------------------------------------------------------------
void ofApp::update() {
	bgm.setVolume(bgmvol);
	
	bTimingInfo = timingToggle;

	if (bLanderLoaded && !bCrashed) {
		// Calculate velocity for collision force detection
		ofVec3f currentPos = lander.getPosition();
		landerVelocity = currentPos - lastLanderPosition;
		lastLanderPosition = currentPos;
		
		ofVec3f min = lander.getSceneMin() + lander.getPosition();
		ofVec3f max = lander.getSceneMax() + lander.getPosition();
		Box bounds = Box(Vector3(min.x, min.y, min.z), Vector3(max.x, max.y, max.z));

		
		ofVec3f landerPos = lander.getPosition();
		ofVec3f onboardPos = landerPos + onboardOffset;
		cowpovcam.setPosition(onboardPos);
		cowpovcam.lookAt(onboardPos, ofVec3f(0, 1, 0));
		
		vector<Box> currentColBoxes;
		octree.intersect(bounds, octree.root, currentColBoxes);
		collisionBoxCount = currentColBoxes.size();

		// Improved collision detection threshold
		if (collisionBoxCount >= 10) {
			if (!bInCollision) {
				bInCollision = true;
				collisionNormal = getAverageNormalFromCollision();
				collisionForce = calculateCollisionForce();
				
				// Check for crash due to excessive force
				if (collisionForce > crashThreshold) {
					bCrashed = true;
					cout << "CRASH! Excessive force: " << collisionForce << endl;
					return;
				}
				
				// Apply impulse response for realistic bounce
				if (!bCollisionResolution) {
					applyImpulseResponse();
				}
			}
		} else {
			if (!bCollisionResolution) {
				lastValidPosition = lander.getPosition();
			}
			bInCollision = false;
		}

		if (bCollisionResolution && bInCollision) {
			float stepSize = 0.05;
			ofVec3f newPos = lander.getPosition() + (collisionNormal * stepSize);
			lander.setPosition(newPos.x, newPos.y, newPos.z);

			ofVec3f newMin = lander.getSceneMin() + lander.getPosition();
			ofVec3f newMax = lander.getSceneMax() + lander.getPosition();
			Box newBounds = Box(Vector3(newMin.x, newMin.y, newMin.z), Vector3(newMax.x, newMax.y, newMax.z));

			vector<Box> checkBoxes;
			octree.intersect(newBounds, octree.root, checkBoxes);
			colBoxList=checkBoxes;
			if (checkBoxes.size() < 10) {
				bCollisionResolution = false;
				bInCollision = false;
				lastValidPosition = lander.getPosition();
			}
		}
	}
	
	// Compute altitude with smoothing to reduce jitter
	float rawAltitude = computeAltitude();
	if (hasAltitudeHit) {
		// Apply exponential smoothing
		smoothedAltitude = smoothedAltitude * (1.0f - altitudeSmoothingFactor) + rawAltitude * altitudeSmoothingFactor;
		landerAltitude = smoothedAltitude;
	} else {
		landerAltitude = rawAltitude;
		smoothedAltitude = rawAltitude;
	}
}


float ofApp::computeAltitude() {
	if (!bLanderLoaded) {
		hasAltitudeHit = false;
		return 0.0f;
	}

	ofVec3f landerPos = lander.getPosition();
	
	// Use multiple rays from different points of the lander for better accuracy
	vector<ofVec3f> rayOrigins;
	rayOrigins.push_back(landerPos + ofVec3f(0, 50, 0));     // center
	rayOrigins.push_back(landerPos + ofVec3f(0.5, 50, 0));   // front
	rayOrigins.push_back(landerPos + ofVec3f(-0.5, 50, 0));  // back
	rayOrigins.push_back(landerPos + ofVec3f(0, 50, 0.5));   // right
	rayOrigins.push_back(landerPos + ofVec3f(0, 50, -0.5));  // left
	
	ofVec3f rayDir = ofVec3f(0, -1, 0);
	
	float minAltitude = std::numeric_limits<float>::infinity();
	bool foundAnyHit = false;
	ofVec3f closestGroundPoint;

	// Cast multiple rays and find the minimum altitude
	for (const ofVec3f& origin : rayOrigins) {
		Ray ray(
			Vector3(origin.x, origin.y, origin.z),
			Vector3(rayDir.x, rayDir.y, rayDir.z)
		);

		TreeNode hitNode;
		bool hit = octree.intersect(ray, octree.root, hitNode);

		if (hit && hitNode.points.size() > 0) {
			// Find the highest terrain point in the intersected node
			float maxY = -std::numeric_limits<float>::infinity();
			ofVec3f localGroundPoint;

			for (int idx : hitNode.points) {
				ofVec3f v = octree.mesh.getVertex(idx);
				// Only consider points that are reasonably close horizontally
				float horizontalDist = sqrt(
					pow(v.x - landerPos.x, 2) + pow(v.z - landerPos.z, 2)
				);
				
				if (horizontalDist < 5.0f && v.y > maxY) {
					maxY = v.y;
					localGroundPoint = v;
				}
			}
			
			if (maxY > -std::numeric_limits<float>::infinity()) {
				float landerBottomY = lander.getSceneMin().y + landerPos.y;
				float localAltitude = landerBottomY - localGroundPoint.y;
				
				if (localAltitude < minAltitude) {
					minAltitude = localAltitude;
					closestGroundPoint = localGroundPoint;
					foundAnyHit = true;
				}
			}
		}
	}
	
	if (!foundAnyHit) {
		hasAltitudeHit = false;
		return 0.0f;
	}

	hasAltitudeHit = true;
	return minAltitude;
}


//--------------------------------------------------------------
void ofApp::draw() {

	// clear screen color & depth
	   ofBackground(ofColor::black);

	   ofPushStyle();
	   ofDisableDepthTest();   // ignore depth for background
	   ofDisableLighting();    // don't let GL lights affect the image

	   if (backgroundImage.isAllocated()) {
		   backgroundImage.draw(0, 0, ofGetWidth(), ofGetHeight());
	   }

	   ofEnableDepthTest();    // turn depth back on for 3D
	   ofPopStyle();

	glDepthMask(false);
	if (!bHide) gui.draw();
	glDepthMask(true);

	ofCamera* activeCam = nullptr;

	switch (currentCam) {
		case CAM_EASYCAM:
			activeCam = &cam;
			break;
		case CAM_COWPOV:
			activeCam = &cowpovcam;
			break;
	}

	if (activeCam) activeCam->begin();

	
	ofPushMatrix();
	if (bWireframe) { // wireframe mode  (include axis)
		ofDisableLighting();
		ofSetColor(ofColor::slateGray);
		mars.drawWireframe();
		if (bLanderLoaded) {
			lander.drawWireframe();
			if (!bTerrainSelected) drawAxis(lander.getPosition());
		}
		if (bTerrainSelected) drawAxis(ofVec3f(0, 0, 0));
	} else {
		
		ofEnableLighting(); // shaded mode
		mars.drawFaces();
		
		money1.drawFaces();
			money2.drawFaces();
			money3.drawFaces();
		ofMesh mesh;
		if (bLanderLoaded) {

			int meshCount = lander.getMeshCount();

			ofPushMatrix();
				   ofMultMatrix(lander.getModelMatrix());

			glDepthMask(GL_TRUE);
			ofEnableAlphaBlending();

			for (int i = 0; i < meshCount; ++i) {
				if (i == glassMeshIndex) continue;   // skip dome in opaque pass
				ofMesh mesh = lander.getMesh(i);
				ofMaterial mat = lander.getMaterialForMesh(i);
				mat.begin();
				mesh.drawFaces();
				mat.end();
			}


				glDepthMask(GL_FALSE);   //no write depth for glass

				ofMesh mesh = lander.getMesh(glassMeshIndex);
				ofMaterial mat = lander.getMaterialForMesh(glassMeshIndex);

				ofFloatColor c = mat.getDiffuseColor();
				c.a = 0.20f;
				mat.setDiffuseColor(c);

				mat.begin();
				mesh.drawFaces();
				mat.end();

			glDepthMask(GL_TRUE);    // restore depth writes
					ofDisableAlphaBlending();

					ofPopMatrix();
			if (!bTerrainSelected) drawAxis(lander.getPosition());
			if (bDisplayBBoxes) {
				ofNoFill();
				ofSetColor(ofColor::white);
				for (int i = 0; i < lander.getNumMeshes(); i++) {
					ofPushMatrix();
					ofMultMatrix(lander.getModelMatrix());
					ofRotate(-90, 1, 0, 0);
					Octree::drawBox(bboxList[i]);
					ofPopMatrix();
				}
			}

			if (bLanderSelected) {

				ofVec3f min = lander.getSceneMin() + lander.getPosition();
				ofVec3f max = lander.getSceneMax() + lander.getPosition();

				Box bounds = Box(Vector3(min.x, min.y, min.z), Vector3(max.x, max.y, max.z));
				ofSetColor(ofColor::white);
				Octree::drawBox(bounds);

				// draw colliding boxes
				for (int i = 0; i < colBoxList.size(); i++) {
					ofNoFill();
					Octree::drawBox(colBoxList[i]);
				}
			}

			ofDisableAlphaBlending();
		}

	}
	if (bTerrainSelected) drawAxis(ofVec3f(0, 0, 0));

	// recursively draw octree
	//
	ofDisableLighting();
	int level = 0;
	//	ofNoFill();

	if (bDisplayLeafNodes) {
		octree.drawLeafNodes(octree.root);
		cout << "num leaf: " << octree.numLeaf << endl;
	} else if (bDisplayOctree) {
		octree.draw(numLevels, 0, levelColors);
	}

	ofPopMatrix();
	
	if (activeCam) activeCam->end();
	
	// Display altitude and collision information
	ofSetColor(255);
	int yPos = 50;
	
	if (bCrashed) {
		ofSetColor(ofColor::red);
		ofDrawBitmapStringHighlight("*** CRASHED ***", 20, yPos);
		yPos += 20;
		ofDrawBitmapStringHighlight("Collision Force: " + ofToString(collisionForce, 2), 20, yPos);
		yPos += 20;
	} else if (bInCollision) {
		ofSetColor(ofColor::yellow);
		ofDrawBitmapStringHighlight("COLLISION DETECTED", 20, yPos);
		yPos += 20;
		ofSetColor(255);
		ofDrawBitmapStringHighlight("Force: " + ofToString(collisionForce, 2), 20, yPos);
		yPos += 20;
		ofDrawBitmapStringHighlight("Collision Boxes: " + ofToString(collisionBoxCount), 20, yPos);
		yPos += 20;
	}
	
	ofSetColor(255);
	if (hasAltitudeHit) {
		string altColor = landerAltitude < 2.0 ? "LOW" : "";
		ofDrawBitmapStringHighlight("Altitude: " + ofToString(landerAltitude, 2) + " " + altColor,
									20, yPos);
	} else {
		ofDrawBitmapStringHighlight("Altitude: N/A (Off terrain)",
									20, yPos);
	}
	
	// Show help text at bottom
	yPos = ofGetHeight() - 60;
	ofSetColor(200);
	if (bCrashed) {
		ofDrawBitmapStringHighlight("Press 'R' to reset lander", 20, yPos);
	} else {
		ofDrawBitmapStringHighlight("Collision Detection Active | Crash threshold: " + ofToString(crashThreshold, 1), 20, yPos);
		yPos += 15;
		ofDrawBitmapStringHighlight("Press 'K' to enable collision resolution | Press 'R' to reset", 20, yPos);
	}

}

//
// Draw an XYZ axis in RGB at world (0,0,0) for reference.
//
void ofApp::drawAxis(ofVec3f location) {

	ofPushMatrix();
	ofTranslate(location);

	ofSetLineWidth(1.0);

	// X Axis
	ofSetColor(ofColor(255, 0, 0));
	ofDrawLine(ofPoint(0, 0, 0), ofPoint(1, 0, 0));

	// Y Axis
	ofSetColor(ofColor(0, 255, 0));
	ofDrawLine(ofPoint(0, 0, 0), ofPoint(0, 1, 0));

	// Z Axis
	ofSetColor(ofColor(0, 0, 255));
	ofDrawLine(ofPoint(0, 0, 0), ofPoint(0, 0, 1));

	ofPopMatrix();
}

void ofApp::keyPressed(int key) {

	switch (key) {
	case 'B':
	case 'b':
		bDisplayBBoxes = !bDisplayBBoxes;
		break;
	case 'C':
	case 'c':
		if (cam.getMouseInputEnabled())
			cam.disableMouseInput();
		else
			cam.enableMouseInput();
		break;
	case 'F':
	case 'f':
		ofToggleFullscreen();
		break;
	case 'H':
	case 'h':
		break;
	case 'L':
	case 'l':
		bDisplayLeafNodes = !bDisplayLeafNodes;
		break;
	case 'O':
	case 'o':
		bDisplayOctree = !bDisplayOctree;
		break;
	case 'k':
	case 'K':
		if (bLanderLoaded && bInCollision && !bCollisionResolution) {
			bCollisionResolution = true;
		}
		break;
	case 'r':
		cam.reset();
		break;
	case 'R':
		// Reset lander after crash
		resetLander();
		break;
	case 's':
		savePicture();
		break;
	case 't':
		setCameraTarget();
		break;
	case 'u':
		break;
	case 'w':
		toggleWireframeMode();
		break;
	case OF_KEY_ALT:
		cam.enableMouseInput();
		bAltKeyDown = true;
		break;
	case OF_KEY_CONTROL:
		bCtrlKeyDown = true;
		break;
	case OF_KEY_SHIFT:
		break;
	case OF_KEY_DEL:
		break;
			
	case '1':
		currentCam = CAM_EASYCAM;
		cam.enableMouseInput();
		break;

	case '2':
		if (bLanderLoaded) {
			currentCam = CAM_COWPOV; //onboard cam?
			cowpovcam.disableMouseInput();
		}
		break;
	
	case '3':
			//currentcam=trackingcam
			break;
			
	default:
		break;
	}
}

void ofApp::toggleWireframeMode() {
	bWireframe = !bWireframe;
}

void ofApp::toggleSelectTerrain() {
	bTerrainSelected = !bTerrainSelected;
}

void ofApp::togglePointsDisplay() {
	bDisplayPoints = !bDisplayPoints;
}

void ofApp::keyReleased(int key) {

	switch (key) {

	case OF_KEY_ALT:
		cam.disableMouseInput();
		bAltKeyDown = false;
		break;
	case OF_KEY_CONTROL:
		bCtrlKeyDown = false;
		break;
	case OF_KEY_SHIFT:
		break;
	default:
		break;
	}
}

//--------------------------------------------------------------
void ofApp::mouseMoved(int x, int y) {
}

//--------------------------------------------------------------
void ofApp::mousePressed(int x, int y, int button) {

	// if moving camera, don't allow mouse interaction
	//
	if (cam.getMouseInputEnabled()) return;

	// if moving camera, don't allow mouse interaction
	//
	if (cam.getMouseInputEnabled()) return;

	// if rover is loaded, test for selection
	//
	if (bLanderLoaded) {
		glm::vec3 origin = cam.getPosition();
		glm::vec3 mouseWorld = cam.screenToWorld(glm::vec3(mouseX, mouseY, 0));
		glm::vec3 mouseDir = glm::normalize(mouseWorld - origin);

		ofVec3f min = lander.getSceneMin() + lander.getPosition();
		ofVec3f max = lander.getSceneMax() + lander.getPosition();

		Box bounds = Box(Vector3(min.x, min.y, min.z), Vector3(max.x, max.y, max.z));
		bool hit = bounds.intersect(Ray(Vector3(origin.x, origin.y, origin.z), Vector3(mouseDir.x, mouseDir.y, mouseDir.z)), 0, 10000);
		if (hit) {
			bLanderSelected = true;
			mouseDownPos = getMousePointOnPlane(lander.getPosition(), cam.getZAxis());
			mouseLastPos = mouseDownPos;
			bInDrag = true;
		} else {
			bLanderSelected = false;
		}
	}
}

bool ofApp::raySelectWithOctree(ofVec3f & pointRet) {
	ofVec3f mouse(mouseX, mouseY);
	ofVec3f rayPoint = cam.screenToWorld(mouse);
	ofVec3f rayDir = rayPoint - cam.getPosition();
	rayDir.normalize();
	Ray ray = Ray(Vector3(rayPoint.x, rayPoint.y, rayPoint.z),
		Vector3(rayDir.x, rayDir.y, rayDir.z));

	float startTime = ofGetElapsedTimeMillis();
	pointSelected = octree.intersect(ray, octree.root, selectedNode);
	float endTime = ofGetElapsedTimeMillis();
	lastRaySearchTime = endTime - startTime;

	if (pointSelected) {
		pointRet = octree.mesh.getVertex(selectedNode.points[0]);

		if (bTimingInfo) {
			cout << "Ray Search: " << lastRaySearchTime << " ms at (" << mouseX << ", " << mouseY << ")" << endl;
		}
	}
	return pointSelected;
}

//--------------------------------------------------------------
void ofApp::mouseDragged(int x, int y, int button) {

	// if moving camera, don't allow mouse interaction
	//
	if (cam.getMouseInputEnabled()) return;

	if (bInDrag) {

		glm::vec3 landerPos = lander.getPosition();

		glm::vec3 mousePos = getMousePointOnPlane(landerPos, cam.getZAxis());
		glm::vec3 delta = mousePos - mouseLastPos;

		landerPos += delta;
		lander.setPosition(landerPos.x, landerPos.y, landerPos.z);
		mouseLastPos = mousePos;

		ofVec3f min = lander.getSceneMin() + lander.getPosition();
		ofVec3f max = lander.getSceneMax() + lander.getPosition();

		Box bounds = Box(Vector3(min.x, min.y, min.z), Vector3(max.x, max.y, max.z));

		colBoxList.clear();
		octree.intersect(bounds, octree.root, colBoxList);

		/*if (bounds.overlap(testBox)) {
			cout << "overlap" << endl;
		}
		else {
			cout << "OK" << endl;
		}*/

	} else {
		ofVec3f p;
		raySelectWithOctree(p);
	}
}

//--------------------------------------------------------------
void ofApp::mouseReleased(int x, int y, int button) {
	bInDrag = false;
}

// Set the camera to use the selected point as it's new target
//
void ofApp::setCameraTarget() {
}

//--------------------------------------------------------------
void ofApp::mouseEntered(int x, int y) {
}

//--------------------------------------------------------------
void ofApp::mouseExited(int x, int y) {
}

//--------------------------------------------------------------
void ofApp::windowResized(int w, int h) {
}

//--------------------------------------------------------------
void ofApp::gotMessage(ofMessage msg) {
}

//--------------------------------------------------------------
// setup basic ambient lighting in GL  (for now, enable just 1 light)
//
void ofApp::initLightingAndMaterials() {

	static float ambient[] = { .5f, .5f, .5, 1.0f };
	static float diffuse[] = { 1.0f, 1.0f, 1.0f, 1.0f };

	static float position[] = { 5.0, 5.0, 5.0, 0.0 };

	static float lmodel_ambient[] = { 1.0f, 1.0f, 1.0f, 1.0f };

	static float lmodel_twoside[] = { GL_TRUE };

	glLightfv(GL_LIGHT0, GL_AMBIENT, ambient);
	glLightfv(GL_LIGHT0, GL_DIFFUSE, diffuse);
	glLightfv(GL_LIGHT0, GL_POSITION, position);

	glLightfv(GL_LIGHT1, GL_AMBIENT, ambient);
	glLightfv(GL_LIGHT1, GL_DIFFUSE, diffuse);
	glLightfv(GL_LIGHT1, GL_POSITION, position);

	glLightModelfv(GL_LIGHT_MODEL_AMBIENT, lmodel_ambient);
	glLightModelfv(GL_LIGHT_MODEL_TWO_SIDE, lmodel_twoside);

	glEnable(GL_LIGHTING);
	glEnable(GL_LIGHT0);
		glEnable(GL_LIGHT1);
	glShadeModel(GL_SMOOTH);
}

void ofApp::savePicture() {
	ofImage picture;
	picture.grabScreen(0, 0, ofGetWidth(), ofGetHeight());
	picture.save("screenshot.png");
	cout << "picture saved" << endl;
}



bool ofApp::mouseIntersectPlane(ofVec3f planePoint, ofVec3f planeNorm, ofVec3f & point) {
	ofVec2f mouse(mouseX, mouseY);
	ofVec3f rayPoint = cam.screenToWorld(glm::vec3(mouseX, mouseY, 0));
	ofVec3f rayDir = rayPoint - cam.getPosition();
	rayDir.normalize();
	return (rayIntersectPlane(rayPoint, rayDir, planePoint, planeNorm, point));
}

//--------------------------------------------------------------
//
// support drag-and-drop of model (.obj) file loading.  when
// model is dropped in viewport, place origin under cursor
//
void ofApp::dragEvent(ofDragInfo dragInfo) {
	if (lander.loadModel(dragInfo.files[0])) {
		bLanderLoaded = true;
		lander.setScaleNormalization(false);
		lander.setPosition(0, 0, 0);
		cout << "number of meshes: " << lander.getNumMeshes() << endl;
		bboxList.clear();
		for (int i = 0; i < lander.getMeshCount(); i++) {
			bboxList.push_back(Octree::meshBounds(lander.getMesh(i)));
		}

		//		lander.setRotation(1, 180, 1, 0, 0);

		// We want to drag and drop a 3D object in space so that the model appears
		// under the mouse pointer where you drop it !
		//
		// Our strategy: intersect a plane parallel to the camera plane where the mouse drops the model
		// once we find the point of intersection, we can position the lander/lander
		// at that location.
		//

		// Setup our rays
		//
		glm::vec3 origin = cam.getPosition();
		glm::vec3 camAxis = cam.getZAxis();
		glm::vec3 mouseWorld = cam.screenToWorld(glm::vec3(mouseX, mouseY, 0));
		glm::vec3 mouseDir = glm::normalize(mouseWorld - origin);
		float distance;

		bool hit = glm::intersectRayPlane(origin, mouseDir, glm::vec3(0, 0, 0), camAxis, distance);
		if (hit) {
			// find the point of intersection on the plane using the distance
			// We use the parameteric line or vector representation of a line to compute
			//
			// p' = p + s * dir;
			//
			glm::vec3 intersectPoint = origin + distance * mouseDir;

			// Now position the lander's origin at that intersection point
			//
			glm::vec3 min = lander.getSceneMin();
			glm::vec3 max = lander.getSceneMax();
			float offset = (max.y - min.y) / 2.0;
			lander.setPosition(intersectPoint.x, intersectPoint.y - offset, intersectPoint.z);

			// set up bounding box for lander while we are at it
			//
			landerBounds = Box(Vector3(min.x, min.y, min.z), Vector3(max.x, max.y, max.z));
		}
	}
}

ofVec3f ofApp::getAverageNormalFromCollision() {
	ofVec3f avgNormal(0, 0, 0);
	int normalCount = 0;

	if (!bLanderLoaded || colBoxList.size() == 0) {
		return ofVec3f(0, 1, 0);
	}

	ofMesh terrainMesh = mars.getMesh(0);
	vector<glm::vec<3, float>> normals = terrainMesh.getNormals();
	vector<glm::vec<3, float>> vertices = terrainMesh.getVertices();

	for (int i = 0; i < colBoxList.size(); i++) {
		for (int j = 0; j < vertices.size(); j++) {
			Vector3 v(vertices[j].x, vertices[j].y, vertices[j].z);
			if (colBoxList[i].inside(v)) {
				if (j < normals.size()) {
					avgNormal += normals[j];
					normalCount++;
				}
			}
		}
	}

	if (normalCount > 0) {
		avgNormal /= normalCount;
		avgNormal.normalize();
	} else {
		avgNormal = ofVec3f(0, 1, 0);
	}

	return avgNormal;
}

// Calculate collision force based on velocity and collision normal
float ofApp::calculateCollisionForce() {
	if (landerVelocity.length() == 0) {
		return 0.0f;
	}
	
	// Project velocity onto collision normal to get impact component
	float impactSpeed = abs(landerVelocity.dot(collisionNormal));
	
	// Force is proportional to impact speed
	// Higher velocities result in higher forces
	return impactSpeed * 100.0f; // Scale factor for game feel
}

// Apply impulse response for realistic bounce behavior
void ofApp::applyImpulseResponse() {
	if (collisionNormal.length() == 0) {
		return;
	}
	
	// Calculate reflection of velocity about the collision normal
	// with a coefficient of restitution (bounciness)
	float restitution = 0.3f; // 0 = no bounce, 1 = perfect bounce
	
	// Decompose velocity into normal and tangent components
	float normalComponent = landerVelocity.dot(collisionNormal);
	ofVec3f normalVelocity = collisionNormal * normalComponent;
	ofVec3f tangentVelocity = landerVelocity - normalVelocity;
	
	// Apply impulse: reverse and dampen normal component, keep tangent
	ofVec3f newVelocity = tangentVelocity - normalVelocity * restitution;
	
	// Apply the impulse by updating position
	ofVec3f impulsePos = lander.getPosition() + newVelocity * 0.5f;
	lander.setPosition(impulsePos.x, impulsePos.y, impulsePos.z);
	
	cout << "Impulse applied. Force: " << collisionForce << " Normal: " 
		 << collisionNormal << endl;
}

// Reset lander to starting position and clear crash state
void ofApp::resetLander() {
	if (!bLanderLoaded) {
		return;
	}
	
	// Reset position to origin
	lander.setPosition(0, 10, 0); // Start at a safe height
	
	// Reset collision state
	bCrashed = false;
	bInCollision = false;
	bCollisionResolution = false;
	collisionForce = 0.0f;
	landerVelocity = ofVec3f(0, 0, 0);
	lastLanderPosition = lander.getPosition();
	lastValidPosition = lander.getPosition();
	colBoxList.clear();
	
	cout << "Lander reset to starting position" << endl;
}


//  intersect the mouse ray with the plane normal to the camera
//  return intersection point.   (package code above into function)
//
glm::vec3 ofApp::getMousePointOnPlane(glm::vec3 planePt, glm::vec3 planeNorm) {
	// Setup our rays
	//
	glm::vec3 origin = cam.getPosition();
	glm::vec3 camAxis = cam.getZAxis();
	glm::vec3 mouseWorld = cam.screenToWorld(glm::vec3(mouseX, mouseY, 0));
	glm::vec3 mouseDir = glm::normalize(mouseWorld - origin);
	float distance;

	bool hit = glm::intersectRayPlane(origin, mouseDir, planePt, planeNorm, distance);

	if (hit) {
		// find the point of intersection on the plane using the distance
		// We use the parameteric line or vector representation of a line to compute
		//
		// p' = p + s * dir;
		//
		glm::vec3 intersectPoint = origin + distance * mouseDir;

		return intersectPoint;
	} else
		return glm::vec3(0, 0, 0);
}
