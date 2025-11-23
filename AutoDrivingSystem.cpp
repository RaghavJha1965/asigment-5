//AutoDrivingSystem.cpp - an autonomous driving system

#define _USE_MATH_DEFINES
#include <cmath>
#include <iostream>
#include <vector>
#include <iomanip>

using namespace std;

// Sensor Data Structures
const double earthCircumference = 40040.00;
struct CameraData {
    // Camera-specific data
    enum class ObjectType {
        none,
        vehicle,
        pedestrian,
        bicycle,
        stopLight,
        speedLimit
    };
    ObjectType object;
};

struct LidarData {
    // LIDAR-specific data
    enum class ObjectType {
        roadCurvature,
        smallObstruction,
        largeObstruction,
    };
    ObjectType object;
};

struct GPSData {
    // GPS-specific data
    double curr_longitude;
    double curr_latitude;
    double dest_longitude;
    double dest_latitude;
};

// Perception Module - processes camera, lidar and GPS data
class PerceptionModule {
    int timer = 0;//increments once per hour
    const int MAX_TIME = 6;
public:
    void processCameraData(CameraData& cameraData);
    void processLidarData(LidarData& lidarData);
    void processGPSData(GPSData& gpsData, double speed, double direction);//update gps data
    void incrementTime() {
        ++timer;
        timer = timer % MAX_TIME;
    }
};

void PerceptionModule::processCameraData(CameraData& cameraData) {
    switch (timer) {
    case 0:
        cameraData.object = CameraData::ObjectType::none;
        break;
    case 1:
        cameraData.object = CameraData::ObjectType::vehicle;
        break;
    case 2:
        cameraData.object = CameraData::ObjectType::pedestrian;
        break;
    case 3:
        cameraData.object = CameraData::ObjectType::bicycle;
        break;
    case 4:
        cameraData.object = CameraData::ObjectType::stopLight;
        break;
    case 5:
        cameraData.object = CameraData::ObjectType::speedLimit;
        break;
    default:
        cameraData.object = CameraData::ObjectType::none;
    }
}

void PerceptionModule::processLidarData(LidarData& lidarData) {
    switch (timer) {
    case 0:
    case 3:
        lidarData.object = LidarData::ObjectType::roadCurvature;
        break;
    case 1:
    case 4:
        lidarData.object = LidarData::ObjectType::smallObstruction;
        break;
    case 2:
    case 5:
        lidarData.object = LidarData::ObjectType::largeObstruction;
        break;
    default:
        lidarData.object = LidarData::ObjectType::roadCurvature;
    }
}

void PerceptionModule::processGPSData(GPSData& gpsData, double speed, double direction) {
    // Process GPS data for localization, mapping, etc.
    gpsData.curr_longitude += 180.0 * speed * sin(M_PI / 180.0 * direction) / earthCircumference;
    gpsData.curr_latitude += 180.0 * speed * cos(M_PI / 180.0 * direction) / earthCircumference;
}

// Planning Module - plans a route based on GPS data and obstacle information (LIDAR data)
class PlanningModule {
public:
    /**
     * Plans the initial route based on current and destination GPS data.
     * Calculates the direction (bearing) in degrees from current to destination.
     * @param gpsData The GPS data containing current and destination coordinates
     * @return The direction in degrees (0-360)
     */
    double planRoute(const GPSData& gpsData) {
        double lat1 = gpsData.curr_latitude * M_PI / 180.0;
        double lat2 = gpsData.dest_latitude * M_PI / 180.0;
        double deltaLon = (gpsData.dest_longitude - gpsData.curr_longitude) * M_PI / 180.0;
        
        double y = sin(deltaLon) * cos(lat2);
        double x = cos(lat1) * sin(lat2) - sin(lat1) * cos(lat2) * cos(deltaLon);
        
        double bearing = atan2(y, x) * 180.0 / M_PI;
        return fmod(bearing + 360.0, 360.0); // Normalize to 0-360
    }
    
    /**
     * Updates the route direction based on camera and LIDAR obstacle data.
     * Adjusts direction to avoid obstructions detected by LIDAR.
     * @param baseDirection The original planned direction
     * @param lidarData The LIDAR data containing obstacle information
     * @param cameraData The camera data (used for context)
     * @return The adjusted direction in degrees
     */
    double updateRoute(double baseDirection, const LidarData& lidarData, const CameraData& cameraData) {
        double adjustedDirection = baseDirection;
        
        // Adjust direction based on LIDAR obstacles
        switch (lidarData.object) {
            case LidarData::ObjectType::roadCurvature:
                // Slight adjustment for road curvature
                adjustedDirection += 2.0;
                break;
            case LidarData::ObjectType::smallObstruction:
                // Moderate adjustment for small obstructions
                adjustedDirection += 5.0;
                break;
            case LidarData::ObjectType::largeObstruction:
                // Larger adjustment for large obstructions
                adjustedDirection += 10.0;
                break;
        }
        
        return fmod(adjustedDirection + 360.0, 360.0); // Normalize to 0-360
    }
    
    /**
     * Calculates the distance between current and destination GPS coordinates using Haversine formula.
     * @param gpsData The GPS data containing current and destination coordinates
     * @return The distance in kilometers
     */
    double calculateDistance(const GPSData& gpsData) {
        double lat1 = gpsData.curr_latitude * M_PI / 180.0;
        double lat2 = gpsData.dest_latitude * M_PI / 180.0;
        double deltaLat = (gpsData.dest_latitude - gpsData.curr_latitude) * M_PI / 180.0;
        double deltaLon = (gpsData.dest_longitude - gpsData.curr_longitude) * M_PI / 180.0;
        
        double a = sin(deltaLat / 2.0) * sin(deltaLat / 2.0) +
                   cos(lat1) * cos(lat2) *
                   sin(deltaLon / 2.0) * sin(deltaLon / 2.0);
        double c = 2.0 * atan2(sqrt(a), sqrt(1.0 - a));
        
        double earthRadiusKm = 6371.0; // Earth's radius in kilometers
        return earthRadiusKm * c;
    }
};

// Control Module - this module brings together gps data, sensor data, and planning data
class ControlModule {
private:
    GPSData gpsData;
    PerceptionModule perceptionModule;
    PlanningModule planningModule;
    double currentSpeed; // in km/h
    double currentDirection; // in degrees

public:
    /**
     * Initializes GPS data with current and destination coordinates.
     * @param currLat Current latitude
     * @param currLon Current longitude
     * @param destLat Destination latitude
     * @param destLon Destination longitude
     */
    void initializeGPS(double currLat, double currLon, double destLat, double destLon) {
        gpsData.curr_latitude = currLat;
        gpsData.curr_longitude = currLon;
        gpsData.dest_latitude = destLat;
        gpsData.dest_longitude = destLon;
        currentSpeed = 50.0; // Default speed in km/h
        currentDirection = 0.0;
    }
    
    /**
     * Adjusts speed and direction based on sensor data processing, route planning, and route updating.
     * Processes camera, LIDAR, and GPS data through the perception module,
     * then plans and updates the route through the planning module.
     */
    void adjustSpeedAndDirection() {
        // Create sensor data objects
        CameraData cameraData;
        LidarData lidarData;
        
        // Process sensor data through perception module
        perceptionModule.processCameraData(cameraData);
        perceptionModule.processLidarData(lidarData);
        
        // Adjust speed based on camera data
        adjustSpeedFromCamera(cameraData);
        
        // Plan route based on GPS data
        double plannedDirection = planningModule.planRoute(gpsData);
        
        // Update route based on camera and LIDAR data
        currentDirection = planningModule.updateRoute(plannedDirection, lidarData, cameraData);
        
        // Update GPS data based on current speed and direction
        perceptionModule.processGPSData(gpsData, currentSpeed, currentDirection);
        
        // Increment time for next hour
        perceptionModule.incrementTime();
    }
    
    /**
     * Adjusts the current speed based on camera-detected objects.
     * @param cameraData The processed camera data
     */
    void adjustSpeedFromCamera(const CameraData& cameraData) {
        switch (cameraData.object) {
            case CameraData::ObjectType::none:
                currentSpeed = 50.0; // Normal speed
                break;
            case CameraData::ObjectType::vehicle:
                currentSpeed = 40.0; // Reduce speed for vehicles
                break;
            case CameraData::ObjectType::pedestrian:
                currentSpeed = 20.0; // Slow down significantly for pedestrians
                break;
            case CameraData::ObjectType::bicycle:
                currentSpeed = 35.0; // Reduce speed for bicycles
                break;
            case CameraData::ObjectType::stopLight:
                currentSpeed = 10.0; // Very slow for stop lights
                break;
            case CameraData::ObjectType::speedLimit:
                currentSpeed = 60.0; // Increase speed for speed limit (highway)
                break;
        }
    }
    
    /**
     * Gets the current GPS data.
     * @return Reference to the GPS data
     */
    GPSData& getGPSData() {
        return gpsData;
    }
    
    /**
     * Gets the current distance to destination.
     * @return Distance in kilometers
     */
    double getDistanceToDestination() {
        return planningModule.calculateDistance(gpsData);
    }
    
    /**
     * Gets the current planned direction.
     * @return Direction in degrees
     */
    double getCurrentDirection() {
        return planningModule.planRoute(gpsData);
    }
    
    /**
     * Checks if the vehicle is within 25km of the destination.
     * @return True if within 25km, false otherwise
     */
    bool isWithinDestination() {
        return getDistanceToDestination() <= 25.0;
    }
};

// Autonomous Driving System - starts, runs and stops the simulation
class AutonomousDrivingSystem {
private:
    ControlModule controlModule;
    const int MAX_HOURS = 24;

public:
    /**
     * Initializes GPS data for the autonomous driving system.
     * @param currLat Current latitude
     * @param currLon Current longitude
     * @param destLat Destination latitude
     * @param destLon Destination longitude
     */
    void initGpsData(double currLat, double currLon, double destLat, double destLon) {
        controlModule.initializeGPS(currLat, currLon, destLat, destLon);
    }
    
    /**
     * Runs the overall simulation for up to 24 hours or until within 25km of destination.
     * At each hour, processes sensor data, adjusts speed and direction, and updates position.
     */
    void runSimulation() {
        int hour = 0;
        
        // Print initial status before first hour
        GPSData& gpsData = controlModule.getGPSData();
        double distance = controlModule.getDistanceToDestination();
        double direction = controlModule.getCurrentDirection();
        
        cout << fixed << setprecision(4);
        cout << "You are at " << gpsData.curr_longitude << " long, " 
             << gpsData.curr_latitude << " lat. You want to be at " 
             << gpsData.dest_longitude << " long, " << gpsData.dest_latitude 
             << " lat. You are " << distance << "km away from your destination." << endl;
        cout << "You need to travel at " << direction << " degrees." << endl;
        cout << endl;
        
        while (hour < MAX_HOURS && !controlModule.isWithinDestination()) {
            // Adjust speed and direction, which also processes sensor data and updates GPS
            controlModule.adjustSpeedAndDirection();
            
            // Print updated status after movement
            gpsData = controlModule.getGPSData();
            distance = controlModule.getDistanceToDestination();
            direction = controlModule.getCurrentDirection();
            
            cout << fixed << setprecision(4);
            cout << "You are at " << gpsData.curr_longitude << " long, " 
                 << gpsData.curr_latitude << " lat. You want to be at " 
                 << gpsData.dest_longitude << " long, " << gpsData.dest_latitude 
                 << " lat. You are " << distance << "km away from your destination." << endl;
            cout << "You need to travel at " << direction << " degrees." << endl;
            cout << endl;
            
            hour++;
        }
    }
};

int main() {
    // Create an autonomous driving system
    AutonomousDrivingSystem autonomousDrivingSystem;
    double latitude1, latitude2;
    double longitude1, longitude2;

    cout << "What is your initial location (latitude): ";
    cin >> latitude1;
    cout << "                             (longitude): ";
    cin >> longitude1;

    cout << "What is your destination location (latitude): ";
    cin >> latitude2;
    cout << "                                 (longitude): ";
    cin >> longitude2;

    autonomousDrivingSystem.initGpsData(latitude1, longitude1, latitude2, longitude2);

    // Process the sensor data
    autonomousDrivingSystem.runSimulation();

    cout << "You have arrived! (close enough)" << endl;

    return 0;
}