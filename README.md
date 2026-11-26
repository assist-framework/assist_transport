# Assist Transport

Assist Transport provides reusable ways to move typed data between components, processes and machines. Specialised adapters preserve the data model of the library they connect.

## Modules

- **`assist_transport_general`** contains the common transport contracts.
- **`assist_transport_cuda`** handles CUDA-resident data.
- **`assist_transport_cv`** transports OpenCV image data.
- **`assist_transport_eigen`** supports Eigen vectors and matrices.
- **`assist_transport_robot`** carries robot state and commands.
- **`assist_transport_sofa`** connects SOFA simulation data.

Applications select only the adapters required by their data sources and destinations.
