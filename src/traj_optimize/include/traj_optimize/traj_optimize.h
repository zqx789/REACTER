#ifndef _TRAJ_OPTIMIZE_H_
#define _TRAJ_OPTIMIZE_H_

#include <ros/ros.h>
#include <Eigen/Eigen>
#include <Eigen/Eigenvalues>
#include <Eigen/Dense>
#include <vector>
#include <algorithm>
#include <iostream>
#include <nav_msgs/Path.h>
#include <std_msgs/Empty.h>
#include <atomic>
#include <cstddef>  
#include <atomic>
#include <cmath>
#include <visualization_msgs/Marker.h>
#include <visualization_msgs/MarkerArray.h>
#include <cmath>
#include <unordered_set>
#include <limits>
#include <utility> 

#include "path_planning/path_planning.h"
#include "uav_utils/visualizer.hpp"
#include "uav_utils/minco.hpp"
#include "uav_utils/trajectory.hpp"
#include "uav_utils/firi.hpp"
#include "uav_utils/generate_sfc.hpp"
#include "uav_utils/geo_utils.hpp"
#include "uav_utils/lbfgs.hpp"
#include "uav_utils/quickhull.hpp"
#include "uav_utils/sdlp.hpp"
#include "uav_utils/decomp_sfc.hpp"
#include "traj_optimize/env.hpp"

namespace traj_optimize {

class TrajOptimizer
{
private:
    
    double map_min_x, map_min_y, map_min_z,
           map_max_x, map_max_y, map_max_z;
    double polyMaxDist, polyInflaSize;
    Eigen::Vector3d map_bound_min, map_bound_max;

    Trajectory<5> planned_traj_;                        
    double trajStamp;

    std::vector<Eigen::MatrixX4d> hRepPolys_;           
    std::vector<Eigen::Vector3d> route_;
    ros::NodeHandle nh_;
    ros::Timer cmdTimer_;
    ros::Subscriber predictSub_;
    std::shared_ptr<visualizer::Visualizer> visualPtr_;     
    std::shared_ptr<decomp_sfc::decompSFC> decompSFCPtr_;   
    shared_ptr<plan_env::SDFMap> sdfMapPtr_;                  
    std::vector<Eigen::MatrixXd> vishPolys_;
    std::shared_ptr<env::Env> envPtr_;          
    std::vector<std::pair<Eigen::Vector3d, Eigen::Vector3d>> initFinalPairs;
    std::vector<Eigen::Vector3d> finalPoints;                

public:   
    typedef Eigen::Matrix3Xd PolyhedronV;
    typedef Eigen::MatrixX4d PolyhedronH;
    typedef std::vector<PolyhedronV> PolyhedraV;
    typedef std::vector<PolyhedronH> PolyhedraH;
    
private:
     double velMax, accMax;
     double weightPos, weightVel, weightAcc, weightT,
                  weightTD, weightRA;
     double smoothFactor, relCostTol;
     int checkPointNum;
     double trackingDistMin, trackingDistMax, relativeAngleThr;
     double lengthPerPiece;
     double maxDist, boxWidth;
     double radiusMin, radiusMax;          

private:
    std::vector<path_planning::FrontEndPts> frontEndMsg_;         
    std::vector<Eigen::Vector3d> frontEndPts_;                    
    target_prediction::PredictionArray predictMsg_;               
    std::vector<Eigen::Vector3d> predictPts_;                     
    std::vector<std::pair<double ,double>> xiPairMsg_;            
    std::vector<Eigen::Vector3d> densifyPts;
    minco::MINCO_S3NU minco;
    Eigen::Matrix3d headPVA;
    Eigen::Matrix3d tailPVA;

    PolyhedraV vPolytopes;          
    PolyhedraH hPolytopes;          
    Eigen::Matrix3Xd shortPath;     

    Eigen::VectorXi pieceIdx;       
    Eigen::VectorXi vPolyIdx;       
    Eigen::VectorXi hPolyIdx;       

    int polyN;                      
    int pieceN;                     
    int spatialDim;                 
    int temporalDim;                

    double smoothEps;               
    int integralRes;
    Eigen::VectorXd magnitudeBd;
    Eigen::VectorXd penaltyWt;
    Eigen::VectorXd physicalPm;
    double allocSpeed;

    lbfgs::lbfgs_parameter_t lbfgs_params;
    Eigen::Matrix3Xd points;                    
    Eigen::VectorXd times;                      
    Eigen::Matrix3Xd gradByPoints;              
    Eigen::VectorXd gradByTimes;                
    Eigen::MatrixX3d partialGradByCoeffs;       
    Eigen::VectorXd partialGradByTimes;         

    std::vector<Eigen::Vector3d> pred_pts;
    std::vector<double> pred_directs;

public:
    TrajOptimizer(){};
    ~TrajOptimizer(){};

    void init(ros::NodeHandle& nh, shared_ptr<plan_env::SDFMap>& map);
    void getParams(ros::NodeHandle& nh);
    void cmdCallback(const ros::TimerEvent& e);
    bool runOptimization(const std::vector<path_planning::FrontEndPts>& frontEndMsg,       
                         const Eigen::Matrix3d& startPVA,                                  
                         const target_prediction::PredictionArray& predictMsg,             
                         const std::vector<std::pair<double ,double>>& xiPairMsg);         

    bool optimizeConfig(const std::vector<Eigen::MatrixX4d>& hPolys,      
                        const std::vector<int>& overlapPointIndex,        
                        const Eigen::Matrix3d& startPVA);                 
    bool optimizeConfig1(const Eigen::Matrix3d& startPVA,                  
                         const Eigen::Matrix3d& endPVA,
                         const double& lengthPiece);          
    void getShortestPath(const Eigen::Vector3d& ini,
                         const Eigen::Vector3d& fin,
                         const PolyhedraV& vPolys,
                         const double& smoothD,
                         Eigen::Matrix3Xd& newRoute);

     int locatePieceIndex(const Eigen::VectorXd& times,        
                         double& t) const;                    
     void insertMidpoints(std::vector<Eigen::Vector4d>& updatedPredPts,
                         std::vector<double>& xiPts); 

    bool optimize(Trajectory<5>& traj, 
                  const double& relCostTol,
                  double& minCost);   

    bool processCorridor(const PolyhedraH &hPs,     
                         PolyhedraV &vPs);          

    void setInitial(std::vector<path_planning::FrontEndPts>& wayPointsStamp,   
                               const Eigen::Matrix3Xd& newRoute,    
                               const Eigen::VectorXi& intervalNs,   
                               Eigen::Matrix3Xd &innerPoints,       
                               Eigen::VectorXd &timeAlloc);         

    void setInitialForDebug(const std::vector<Eigen::Vector3d>& wayPts,  
                            const Eigen::VectorXi &piecesIdx,
                            Eigen::Matrix3Xd& innerPoints,     
                            Eigen::VectorXd& timeAlloc);        

    Eigen::VectorXi countOccurrences(const std::vector<int>& path_index); 
    bool isPointInsidePolyhedron(const Eigen::Matrix3Xd& vPolys, 
                                 const Eigen::Vector3d& point);
     double costFunction(void* ptr,
                               const Eigen::VectorXd& x,
                               Eigen::VectorXd& g);


    bool trackingDistPenalty(const Eigen::Vector3d& p,              
                             const Eigen::Vector3d& target_p,       
                             const double& xi,
                             Eigen::Vector3d& gradp,
                             double& costp); 
    double penF(const double& x, double& grad); 

     void addContConstraint(const Eigen::VectorXd &cur_times,    
                                  const Eigen::MatrixX3d &coeffs,      
                                  const Eigen::VectorXi &hIdx,         
                                  const PolyhedraH &hPolys,            
                                  double &cost,                        
                                  Eigen::VectorXd &gradT,              
                                  Eigen::MatrixX3d &gradC);            
    
     void addDiscreConstraint(const Eigen::VectorXd &cur_times,      
                             const Eigen::MatrixX3d &coeffs,        
                             double &cost,                          
                             Eigen::VectorXd& gradT,                
                             Eigen::MatrixX3d& gradC);              

    void visualization();
    Trajectory<5>& getOptTraj();
    bool trajColliCheck(const Trajectory<5>& traj, 
                        const ros::Time& t_start, 
                        const double& check_dur); 
    
     inline void forwardT(const Eigen::VectorXd &tau, Eigen::VectorXd &T);
    
    template <typename EIGENVEC>
     inline void backwardT(const Eigen::VectorXd &T, EIGENVEC &tau);

    template <typename EIGENVEC>
     inline void backwardGradT(const Eigen::VectorXd &tau,
                                     const Eigen::VectorXd &gradT,
                                     EIGENVEC &gradTau);

     inline void forwardP(const Eigen::VectorXd &xi,
                                const Eigen::VectorXi &vIdx,
                                const PolyhedraV &vPolys,
                                Eigen::Matrix3Xd &P);

     inline double costTinyNLS(void *ptr,
                                     const Eigen::VectorXd &xi,
                                     Eigen::VectorXd &gradXi);

    
    template <typename EIGENVEC>
     inline void backwardP(const Eigen::Matrix3Xd &P,
                                 const Eigen::VectorXi &vIdx,
                                 const PolyhedraV &vPolys,
                                 EIGENVEC &xi);
    
    template <typename EIGENVEC>
     inline void backwardGradP(const Eigen::VectorXd &xi,
                                     const Eigen::VectorXi &vIdx,
                                     const PolyhedraV &vPolys,
                                     const Eigen::Matrix3Xd &gradP,
                                     EIGENVEC &gradXi);

     inline double costDistance(void *ptr,
                                     const Eigen::VectorXd &xi,
                                     Eigen::VectorXd &gradXi);

     inline bool smoothedL1(const double &x,     
                                const double &mu,   
                                double &f,          
                                double &df);        

    template <typename EIGENVEC>
     inline void normRetrictionLayer(const Eigen::VectorXd &xi,
                                        const Eigen::VectorXi &vIdx,
                                        const PolyhedraV &vPolys,
                                        double &cost,
                                        EIGENVEC &gradXi);

};

}
#endif