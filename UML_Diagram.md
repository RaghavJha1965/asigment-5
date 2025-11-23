# UML Diagram - Multimodal Input Design Pattern

## Autonomous Driving System

```mermaid
classDiagram
    class CameraData {
        +ObjectType object
        +enum ObjectType
        none
        vehicle
        pedestrian
        bicycle
        stopLight
        speedLimit
    }
    
    class LidarData {
        +ObjectType object
        +enum ObjectType
        roadCurvature
        smallObstruction
        largeObstruction
    }
    
    class GPSData {
        +double curr_longitude
        +double curr_latitude
        +double dest_longitude
        +double dest_latitude
    }
    
    class PerceptionModule {
        -int timer
        -const int MAX_TIME
        +processCameraData(CameraData&)
        +processLidarData(LidarData&)
        +processGPSData(GPSData&, double, double)
        +incrementTime()
    }
    
    class PlanningModule {
        +planRoute(GPSData&) double
        +updateRoute(double, LidarData&, CameraData&) double
        +calculateDistance(GPSData&) double
    }
    
    class ControlModule {
        -GPSData gpsData
        -PerceptionModule perceptionModule
        -PlanningModule planningModule
        -double currentSpeed
        -double currentDirection
        +initializeGPS(double, double, double, double)
        +adjustSpeedAndDirection()
        -adjustSpeedFromCamera(CameraData&)
        +getGPSData() GPSData&
        +getDistanceToDestination() double
        +getCurrentDirection() double
        +isWithinDestination() bool
    }
    
    class AutonomousDrivingSystem {
        -ControlModule controlModule
        -const int MAX_HOURS
        +initGpsData(double, double, double, double)
        +runSimulation()
    }
    
    %% Relationships
    PerceptionModule ..> CameraData : processes
    PerceptionModule ..> LidarData : processes
    PerceptionModule ..> GPSData : processes
    
    ControlModule *-- PerceptionModule : contains
    ControlModule *-- PlanningModule : contains
    ControlModule *-- GPSData : contains
    ControlModule ..> CameraData : uses
    ControlModule ..> LidarData : uses
    
    PlanningModule ..> GPSData : uses
    PlanningModule ..> LidarData : uses
    PlanningModule ..> CameraData : uses
    
    AutonomousDrivingSystem *-- ControlModule : contains
```

## Data Flow Diagram

```mermaid
graph TD
    A[Camera Sensor] --> B[CameraData]
    C[LIDAR Sensor] --> D[LidarData]
    E[GPS Sensor] --> F[GPSData]
    
    B --> G[PerceptionModule]
    D --> G
    F --> G
    
    G --> H[PlanningModule]
    G --> I[ControlModule]
    
    H --> I
    I --> J[AutonomousDrivingSystem]
    
    style G fill:#e1f5ff
    style H fill:#fff4e1
    style I fill:#e8f5e9
    style J fill:#f3e5f5
```

## Notes

**Multimodal Input Pattern Characteristics:**
- Multiple sensor inputs (Camera, LIDAR, GPS) provide different data modalities
- PerceptionModule processes all modalities to extract meaningful information
- PlanningModule uses processed data to make routing decisions
- ControlModule coordinates all inputs to control the vehicle
- AutonomousDrivingSystem orchestrates the entire system

