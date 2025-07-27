#include "traj_optimize/traj_optimize.h"

namespace traj_optimize
{

void TrajOptimizer::init(ros::NodeHandle& nh, shared_ptr<plan_env::SDFMap>& map)
{   
  nh_ = nh;
  sdfMapPtr_ = map;
  frontEndMsg_.clear();
  frontEndPts_.clear();
  predictMsg_.PredArray.clear();
  predictPts_.clear();
  xiPairMsg_.clear();
  densifyPts.clear();

  getParams(nh_);
  hPolytopes.clear();
  route_.clear();
  initFinalPairs.clear(); 
  decompSFCPtr_.reset(new decomp_sfc::decompSFC(nh_, sdfMapPtr_));
  vishPolys_.clear();
  envPtr_ = std::make_shared<env::Env>(nh_, sdfMapPtr_);

  map_bound_min.x() = map_min_x;
  map_bound_min.y() = map_min_y;
  map_bound_min.z() = map_min_z;
  map_bound_max.x() = map_max_x;
  map_bound_max.y() = map_max_y;
  map_bound_max.z() = map_max_z;

  visualPtr_  = std::make_shared<visualizer::Visualizer>(nh_);
  cmdTimer_ = nh_.createTimer(ros::Duration(0.05), &TrajOptimizer::cmdCallback, this);
} 

void TrajOptimizer::getParams(ros::NodeHandle& nh)
{
    
    nh.getParam("/sdf_map/box_min_x", map_min_x);
    nh.getParam("/sdf_map/box_min_y", map_min_y);              
    nh.getParam("/sdf_map/box_min_z", map_min_z);            
    nh.getParam("/sdf_map/box_max_x", map_max_x);
    nh.getParam("/sdf_map/box_max_y", map_max_y);
    nh.getParam("/sdf_map/box_max_z", map_max_z);
    nh.getParam("/traj_optimize/PolyMaxDist", polyMaxDist);
    nh.getParam("/traj_optimize/PolyInflaSize", polyInflaSize);
    nh.getParam("/traj_optimize/VelMax", velMax);
    nh.getParam("/traj_optimize/AccMax", accMax);
    nh.getParam("/traj_optimize/WeightPos", weightPos);
    nh.getParam("/traj_optimize/WeightVel", weightVel);
    nh.getParam("/traj_optimize/WeightAcc", weightAcc);
    nh.getParam("/traj_optimize/WeightT", weightT);
    nh.getParam("/traj_optimize/WeightTD", weightTD);
    nh.getParam("/traj_optimize/WeightRA", weightRA);
    nh.getParam("/traj_optimize/CheckPointNum", checkPointNum);
    nh.getParam("/traj_optimize/SmoothFactor", smoothFactor);
    nh.getParam("/traj_optimize/RelCostTol", relCostTol);
    nh.getParam("/traj_optimize/TrackingDistMin", trackingDistMin);
    nh.getParam("/traj_optimize/TrackingDistMax", trackingDistMax);
    nh.getParam("/traj_optimize/TelativeAngleThr", relativeAngleThr);
    nh.getParam("/traj_optimize/LengthPerPiece", lengthPerPiece);
    nh.getParam("/traj_optimize/MaxDist", maxDist);
    nh.getParam("/traj_optimize/BoxWidth", boxWidth);
    
    nh.getParam("/path_planning/radiusMin", radiusMin);
    nh.getParam("/path_planning/radiusMax", radiusMin);
}

void TrajOptimizer::cmdCallback(const ros::TimerEvent& e)
{ 
  visualPtr_ ->visualizePolytopes(hPolytopes,
                                  "polytope_mesh_visual", 
                                  "polytope_edge_visual");
  visualPtr_ ->speedPub(planned_traj_, trajStamp, "speed");
  visualPtr_ -> visualizeWaypoints(densifyPts, visualizer::PINK, "densifyPoints");
}


bool TrajOptimizer::runOptimization(const std::vector<path_planning::FrontEndPts>& frontEndMsg,       
                                    const Eigen::Matrix3d& startPVA,                                  
                                    const target_prediction::PredictionArray& predictMsg,             
                                    const std::vector<std::pair<double ,double>>& xiPairMsg)
{ 
  if (frontEndMsg.size() != predictMsg.PredArray.size())
  {
      ROS_WARN_THROTTLE(1.0, "Drone front-end waypts doesnt equal target predict points");
      return false;
  }
  frontEndMsg_ = frontEndMsg;    
  predictMsg_ = predictMsg;
  xiPairMsg_ = xiPairMsg;
  
  frontEndPts_.clear();
  frontEndPts_.resize(frontEndMsg_.size());
  for (size_t i = 0; i < frontEndMsg_.size(); ++i) 
  {
      frontEndPts_[i] = frontEndMsg_[i].position;
  }
  
  predictPts_.clear();                                        
  for (size_t i = 0; i < predictMsg_.PredArray.size(); i++)
  {
      Eigen::Vector3d temp_pos(predictMsg_.PredArray[i].position.x,
                               predictMsg_.PredArray[i].position.y,
                               predictMsg_.PredArray[i].position.z);
      predictPts_.push_back(temp_pos);
  }
  
  std::vector<Eigen::MatrixXd> hPolys;
  std::vector<int> keyPointsIndex;

  densifyPts = frontEndPts_;
  bool densify_flag = envPtr_ -> densifyPoint(densifyPts);
  if (!densify_flag)
  { 
    ROS_WARN_THROTTLE(1.0, "FrontEnd points densify failed");
    return false;
  }

  ros::Time t_start_1 = ros::Time::now();
  decompSFCPtr_ -> generateSFC(densifyPts,                 
                               maxDist,
                               boxWidth,
                               hPolys);
  decompSFCPtr_ -> convertPolyhedrons(hPolys, hPolytopes);   
  double time_SFC_generation = (ros::Time::now() - t_start_1).toSec() * 1000.0;
  ROS_INFO_STREAM("TFC generation time: " << time_SFC_generation << " ms");

  ros::Time t_start_2 = ros::Time::now();
  Eigen::Matrix3d endPVA;
  endPVA << frontEndPts_.back(), Eigen::Vector3d::Zero(), Eigen::Vector3d::Zero();
  bool config_flag = optimizeConfig1(startPVA,
                                     endPVA,
                                     lengthPerPiece);
  if (!config_flag)
  {
      ROS_WARN_THROTTLE(1.0, "OptimizeConfig failed");
      return false;
  }

  double totalCost;
  bool optimize_flag = optimize(planned_traj_, relCostTol, totalCost);
  double time_optimization = (ros::Time::now() - t_start_2).toSec() * 1000.0;
  ROS_INFO_STREAM("Optimization time: " << time_optimization << " ms");
  if (optimize_flag)
  {
     return true;
  }
  else{
     return false;
  }
}

Trajectory<5>& TrajOptimizer::getOptTraj()
{
    return planned_traj_;
}

bool TrajOptimizer::trajColliCheck(const Trajectory<5>& traj, 
                                   const ros::Time& t_start, 
                                   const double& check_dur) 
{
    double t0 = (ros::Time::now() - t_start).toSec();
    t0 = t0 > 0.0 ? t0 : 0.0;
    
    double delta_t = check_dur < traj.getTotalDuration() ? check_dur : traj.getTotalDuration();
    for (double t = t0; t < t0 + delta_t; t += 0.01) 
    {   
        Eigen::Vector3i index;
        Eigen::Vector3d pos = traj.getPos(t);
        sdfMapPtr_ -> posToIndex(pos, index);
        if (sdfMapPtr_ -> isOccupied(index)) 
        {
            return false;
        }
    }
    return true;
}

bool TrajOptimizer::optimizeConfig(const std::vector<Eigen::MatrixX4d>& hPolys,      
                                   const std::vector<int>& overlapPointIndex,        
                                   const Eigen::Matrix3d& startPVA)                  
{   
    polyN = hPolytopes.size();                     
    for (int i = 0; i < polyN; i++)             
    {            
        const Eigen::ArrayXd norms = hPolytopes[i].leftCols<3>().rowwise().norm();   
        hPolytopes[i].array().colwise() /= norms;
    }
    
    if (!processCorridor(hPolytopes, vPolytopes))
    {   
        return false;
    }
    
    pieceIdx.resize(polyN);
    for (int i = 1; i <= polyN; i++) 
    {
        pieceIdx[i - 1] = overlapPointIndex[i] - overlapPointIndex[i - 1]; 
    }

    for (int i = 0; i < pieceIdx.size(); ++i) 
    {
        if (pieceIdx[i] < 0)
        {   

            ROS_INFO_THROTTLE(1.0, "Invalid pieceIdx value");
            return false;
        }
        std::cout << "pieceIdx[" << i << "] = " << pieceIdx[i] << std::endl;
    }

    pieceN = pieceIdx.sum();
    temporalDim = pieceN;           
    spatialDim = 0;                 
    vPolyIdx.resize(pieceN - 1);    
    hPolyIdx.resize(pieceN);        

    for (int i = 0, j = 0, k; i < polyN; i++)     
    {   
        k = pieceIdx(i);
        for (int l = 0; l < k; l++, j++)
        {
            if (l < k - 1)
            {
                vPolyIdx(j) = 2 * i;
                spatialDim += vPolytopes[2 * i].cols();
            }
            else if (i < polyN - 1)
            {
                vPolyIdx(j) = 2 * i + 1;   
                spatialDim += vPolytopes[2 * i + 1].cols();
            }
            hPolyIdx(j) = i;
        }
    }

    for (int i = 0; i < hPolyIdx.size(); ++i) 
    {
        std::cout << "hPolyIdx[" << i << "] = " << hPolyIdx[i] << std::endl;
    }

    for (int i = 0; i < vPolyIdx.size(); ++i) 
    {
        std::cout << "vPolyIdx[" << i << "] = " << vPolyIdx[i] << std::endl;
    }
    
    headPVA.col(0) = frontEndPts_.front();
    headPVA.col(1) = startPVA.col(1);
    headPVA.col(2) = startPVA.col(2);
    tailPVA.col(0) = frontEndPts_.back();
    tailPVA.col(1) = Eigen::Vector3d(0.0, 0.0, 0.0);
    tailPVA.col(2) = Eigen::Vector3d(0.0, 0.0, 0.0);
    
    minco.setConditions(headPVA, tailPVA, pieceN);      
    points.resize(3, pieceN - 1);              
    times.resize(pieceN);                  
    gradByPoints.resize(3, pieceN - 1);        
    gradByTimes.resize(pieceN);                
    partialGradByCoeffs.resize(6 * pieceN, 3); 
    partialGradByTimes.resize(pieceN);         
    return true;
}

bool TrajOptimizer::optimizeConfig1(const Eigen::Matrix3d& startPVA,                  
                                    const Eigen::Matrix3d& endPVA,
                                    const double& lengthPiece)                        
{   
    headPVA = startPVA;
    tailPVA = endPVA;
    
    for (size_t i = 0; i < hPolytopes.size(); i++)
    {   
        const Eigen::ArrayXd norms = hPolytopes[i].leftCols<3>().rowwise().norm();
        hPolytopes[i].array().colwise() /= norms;
    }

    if (!processCorridor(hPolytopes, vPolytopes))
    {   
        ROS_INFO_THROTTLE(1.0, "Invalid conversion from hPolys to vPolys");
        return false;
    }
   
    polyN = hPolytopes.size();
    getShortestPath(headPVA.col(0), 
                    tailPVA.col(0),
                    vPolytopes, 
                    0.001, 
                    shortPath);
  
    const Eigen::Matrix3Xd deltas = shortPath.rightCols(polyN) - shortPath.leftCols(polyN);
    pieceIdx = (deltas.colwise().norm() / lengthPiece).cast<int>().transpose();  
    pieceIdx.array() += 1;     
    pieceN = pieceIdx.sum();
    
    temporalDim = pieceN;           
    spatialDim = 0;                 
    vPolyIdx.resize(pieceN - 1);    
    hPolyIdx.resize(pieceN);        
 
    for (int i = 0, j = 0, k; i < polyN; i++)     
    {
        k = pieceIdx(i);
        for (int l = 0; l < k; l++, j++)
        {
            if (l < k - 1)
            {
                vPolyIdx(j) = 2 * i;
                spatialDim += vPolytopes[2 * i].cols();
            }
            else if (i < polyN - 1)
            {
                vPolyIdx(j) = 2 * i + 1;   
                spatialDim += vPolytopes[2 * i + 1].cols();
            }
            hPolyIdx(j) = i;
        }
    }
    
    minco.setConditions(headPVA, tailPVA, pieceN);      
    points.resize(3, pieceN - 1);              
    times.resize(pieceN);                  
    gradByPoints.resize(3, pieceN - 1);        
    gradByTimes.resize(pieceN);                
    partialGradByCoeffs.resize(6 * pieceN, 3); 
    partialGradByTimes.resize(pieceN);         
    return true;
}

bool TrajOptimizer::optimize(Trajectory<5>& traj, 
                             const double& relCostTol,
                             double& minCost)   
{ 
    Eigen::VectorXd x(temporalDim + spatialDim);     
    Eigen::Map<Eigen::VectorXd> tau(x.data(), temporalDim);
    Eigen::Map<Eigen::VectorXd> xi(x.data() + temporalDim, spatialDim);

    setInitial(frontEndMsg_,
               shortPath,
               pieceIdx,
               points,                                     
               times);                                     
    backwardT(times, tau);      
    backwardP(points, vPolyIdx, vPolytopes, xi);           

    lbfgs_params.mem_size = 256;
    lbfgs_params.past = 3;
    lbfgs_params.min_step = 1.0e-32;
    lbfgs_params.g_epsilon = 0.0;
    lbfgs_params.delta = relCostTol;
    auto evaluateWrapper = [](void* instance, const Eigen::VectorXd& x, Eigen::VectorXd& g) -> double {
        return static_cast<TrajOptimizer*>(instance)->costFunction(instance, x, g);
    };

    int ret = lbfgs::lbfgs_optimize(x,
                                    minCost,
                                    evaluateWrapper,    
                                    nullptr,
                                    nullptr,
                                    this,
                                    lbfgs_params);
    if (ret >= 0)
    {   
        forwardT(tau, times);
        forwardP(xi, vPolyIdx, vPolytopes, points);
        
        minco.setParameters(points, times);
        minco.getTrajectory(traj);
        trajStamp = ros::Time::now().toSec();
        
        ROS_INFO_THROTTLE(1.0, "Optimization success,traj.getPieceNum() is: %d", traj.getPieceNum());
        return true;
    }
    else
    {
        traj.clear();
        minCost = INFINITY;
        std::cout << "Optimization Failed: " << lbfgs::lbfgs_strerror(ret) << std::endl;
        return false;
    }
}

void TrajOptimizer::getShortestPath(const Eigen::Vector3d& ini,
                                    const Eigen::Vector3d& fin,
                                    const PolyhedraV& vPolys,
                                    const double& smoothD,
                                    Eigen::Matrix3Xd& newRoute)
{   
    const int overlaps = vPolys.size() / 2;    
    Eigen::VectorXi vSizes(overlaps);          
    for (int i = 0; i < overlaps; i++)
    {                                          
        vSizes(i) = vPolys[2 * i + 1].cols();
    }

    Eigen::VectorXd xi(vSizes.sum());
    for (int i = 0, j = 0; i < overlaps; i++)  
    {                                          
        xi.segment(j, vSizes(i)).setConstant(sqrt(1.0 / vSizes(i)));
        j += vSizes(i);
    }

    double minDistance;                
    void* dataPtrs[4];                     
    dataPtrs[0] = (void *)(&smoothD);      
    dataPtrs[1] = (void *)(&ini);
    dataPtrs[2] = (void *)(&fin);
    dataPtrs[3] = (void *)(&vPolys);
    lbfgs::lbfgs_parameter_t shortest_path_params;
    shortest_path_params.past = 3;
    shortest_path_params.delta = 1.0e-3;
    shortest_path_params.g_epsilon = 1.0e-5;
    auto evaluateWrapper = [](void* instance, const Eigen::VectorXd& x, Eigen::VectorXd& g) -> double {
        return static_cast<TrajOptimizer*>(instance)->costDistance(instance, x, g);
    };

    lbfgs::lbfgs_optimize(xi,
                          minDistance,
                          evaluateWrapper,
                          nullptr,
                          nullptr,
                          dataPtrs,
                          shortest_path_params);
    newRoute.resize(3, overlaps + 2);      
    newRoute.leftCols<1>() = ini;
    newRoute.rightCols<1>() = fin;
    Eigen::VectorXd r;

    for (int i = 0, j = 0, k; i < overlaps; i++, j += k)
    {
        k = vPolys[2 * i + 1].cols();                           
        Eigen::Map<const Eigen::VectorXd> q(xi.data() + j, k);  
        r = q.normalized().head(k - 1);                         
        newRoute.col(i + 1) = vPolys[2 * i + 1].rightCols(k - 1) * r.cwiseProduct(r) +
                              vPolys[2 * i + 1].col(0);
    }
    return;
}

double TrajOptimizer::costFunction(void* ptr,
                                   const Eigen::VectorXd &x,
                                   Eigen::VectorXd &g)
{   
    TrajOptimizer &obj = *(TrajOptimizer *)ptr;
    const int dimTau = obj.temporalDim;
    const int dimXi = obj.spatialDim;

    Eigen::Map<const Eigen::VectorXd> tau(x.data(), dimTau);
    Eigen::Map<const Eigen::VectorXd> xi(x.data() + dimTau, dimXi);
    Eigen::Map<Eigen::VectorXd> gradTau(g.data(), dimTau);
    Eigen::Map<Eigen::VectorXd> gradXi(g.data() + dimTau, dimXi);
    
    forwardT(tau, obj.times);
    forwardP(xi, obj.vPolyIdx, obj.vPolytopes, obj.points);

    double cost = 0; 
    obj.minco.setParameters(obj.points, obj.times);    
    obj.minco.getEnergy(cost);                                         
    obj.minco.getEnergyPartialGradByCoeffs(obj.partialGradByCoeffs);   
    obj.minco.getEnergyPartialGradByTimes(obj.partialGradByTimes);     
    
    addContConstraint(obj.times,
                      obj.minco.getCoeffs(),
                      obj.hPolyIdx,
                      obj.hPolytopes,
                      cost,
                      obj.partialGradByTimes,
                      obj.partialGradByCoeffs);

    addDiscreConstraint(obj.times,
                        obj.minco.getCoeffs(),
                        cost,
                        obj.partialGradByTimes,
                        obj.partialGradByCoeffs);

    obj.minco.propogateGrad(obj.partialGradByCoeffs,    
                            obj.partialGradByTimes,     
                            obj.gradByPoints,           
                            obj.gradByTimes);           

    cost += weightT * obj.times.sum();
    obj.gradByTimes.array() += weightT;
    
    backwardGradT(tau, obj.gradByTimes, gradTau);
    backwardGradP(xi, obj.vPolyIdx, obj.vPolytopes, obj.gradByPoints, gradXi);

    normRetrictionLayer(xi, obj.vPolyIdx, obj.vPolytopes, cost, gradXi);
    return cost;
}

void TrajOptimizer::addContConstraint(const Eigen::VectorXd& cur_times,    
                                      const Eigen::MatrixX3d& coeffs,      
                                      const Eigen::VectorXi& hIdx,         
                                      const PolyhedraH& hPolys,            
                                      double& cost,                        
                                      Eigen::VectorXd& gradT,              
                                      Eigen::MatrixX3d& gradC)             
{   
    Eigen::Vector3d pos, vel, acc, jer, sna;
    Eigen::Vector3d totalGradPos, totalGradVel, totalGradAcc, totalGradJer;
    Eigen::Vector3d gradPos, gradVel, gradAcc;

    double step, alpha;
    double s1, s2, s3, s4, s5;
    Eigen::Matrix<double, 6, 1> beta0, beta1, beta2, beta3, beta4;
    Eigen::Vector3d outerNormal;
    int K, L;
    double violaPos, viola_v, viola_a;
    double grad_costp2h, grad_costv2h, grad_costa2h;
    double omega_j;

    const int pieceNum = cur_times.size();                                
    const double checkPointFrac = 1.0 / checkPointNum;         

    for (int i = 0; i < pieceNum; i++)
    {
        const Eigen::Matrix<double, 6, 3>& c = coeffs.block<6, 3>(i * 6, 0);     
        step = cur_times(i) * checkPointFrac;                                    
        for (int j = 0; j <= checkPointNum; j++)                                 
        {
            s1 = j * step;                                                       
            s2 = s1 * s1;                                                        
            s3 = s2 * s1;                                                        
            s4 = s2 * s2;                                                        
            s5 = s4 * s1;
            beta0(0) = 1.0, beta0(1) = s1, beta0(2) = s2, beta0(3) = s3, beta0(4) = s4, beta0(5) = s5;                            
            beta1(0) = 0.0, beta1(1) = 1.0, beta1(2) = 2.0 * s1, beta1(3) = 3.0 * s2, beta1(4) = 4.0 * s3, beta1(5) = 5.0 * s4;   
            beta2(0) = 0.0, beta2(1) = 0.0, beta2(2) = 2.0, beta2(3) = 6.0 * s1, beta2(4) = 12.0 * s2, beta2(5) = 20.0 * s3;      
            beta3(0) = 0.0, beta3(1) = 0.0, beta3(2) = 0.0, beta3(3) = 6.0, beta3(4) = 24.0 * s1, beta3(5) = 60.0 * s2;           
            beta4(0) = 0.0, beta4(1) = 0.0, beta4(2) = 0.0, beta4(3) = 0.0, beta4(4) = 24.0, beta4(5) = 120.0 * s1;               
            pos = c.transpose() * beta0;                                         
            vel = c.transpose() * beta1;
            acc = c.transpose() * beta2;
            jer = c.transpose() * beta3;
            sna = c.transpose() * beta4;

            double cost_p, cost_v, cost_a;
            gradPos.setZero(), gradVel.setZero(), gradAcc.setZero();

            omega_j = (j == 0 || j == checkPointNum) ? 0.5 : 1.0;
            alpha = j * checkPointFrac;       

            L = hIdx(i);                    
            K = hPolys[L].rows();           

            for (int k = 0; k < K; k++)
            {
                outerNormal = hPolys[L].block<1, 3>(k, 0);
                violaPos = outerNormal.dot(pos) + hPolys[L](k, 3);
                if (smoothedL1(violaPos, smoothFactor, cost_p, grad_costp2h))
                {
                    gradPos += grad_costp2h * outerNormal;     
                    gradC.block<6, 3>(i * 6, 0) += weightPos *  beta0 * gradPos.transpose() * omega_j * step;
                    gradT(i) += weightPos * (checkPointFrac * omega_j * cost_p  + alpha * gradPos.dot(vel) * omega_j * step);       
                    cost +=  omega_j * step * weightPos * cost_p;
                }
            }
            
            viola_v = vel.squaredNorm() - velMax * velMax;      
            if (smoothedL1(viola_v, smoothFactor, cost_v, grad_costv2h))
            {  
                gradVel = grad_costv2h * 2.0 * vel;           

                gradC.block<6, 3>(i * 6, 0) += weightVel * beta1 * gradVel.transpose() * omega_j * step;
                gradT(i) += weightVel * (checkPointFrac * omega_j * cost_v  +  alpha * gradVel.dot(acc) * omega_j * step);       
                cost +=  omega_j * step * weightVel * cost_v;
            }
            
            viola_a = acc.squaredNorm() - accMax * accMax;   
            if (smoothedL1(viola_a, smoothFactor, cost_a, grad_costa2h))
            {  
                gradAcc = grad_costa2h * 2.0 * acc;      

                gradC.block<6, 3>(i * 6, 0) += weightAcc * beta2 * gradAcc.transpose() * omega_j * step;
                gradT(i) += weightAcc * (checkPointFrac * omega_j * cost_a + alpha * gradAcc.dot(jer) *  omega_j * step);
                cost += omega_j * step * weightAcc * cost_a;                      
            }
        }
    }
    return;
}

int TrajOptimizer::locatePieceIndex(const Eigen::VectorXd& times,       
                                    double& t) const                    
{
    int N = times.size();    
    int idx;
    double dur;
    for (idx = 0; idx < N && t > (dur = times[idx]); idx++)
    {
        t -= dur;
    }
    
    if (idx == N)
    {
        idx--;
        t += times[idx];
    }
    return idx;
}

void TrajOptimizer::insertMidpoints(std::vector<Eigen::Vector4d>& updatedPredPts,
                                    std::vector<double>& xiPts) 
{   
    updatedPredPts.clear();
    xiPts.clear();

    if (predictMsg_.PredArray.size() < 2) return; 
    ros::Time timeInit = predictMsg_.PredArray.front().time_stamp;

    for (size_t i = 0; i < predictMsg_.PredArray.size() - 1; ++i) 
    {   
        Eigen::Vector4d tempElement;
        tempElement.setZero();
        tempElement.head<3>() = Eigen::Vector3d(predictMsg_.PredArray[i].position.x,
                                                predictMsg_.PredArray[i].position.y,
                                                predictMsg_.PredArray[i].position.z);
        tempElement(3) = (predictMsg_.PredArray[i].time_stamp - timeInit).toSec();                                      
        updatedPredPts.push_back(tempElement);

        double tempXi = xiPairMsg_[i].first + xiPairMsg_[i].second;     
        xiPts.push_back(tempXi);

        tempElement.setZero();
        tempElement[0] = (predictMsg_.PredArray[i].position.x + predictMsg_.PredArray[i + 1].position.x) / 2.0;
        tempElement[1] = (predictMsg_.PredArray[i].position.y + predictMsg_.PredArray[i + 1].position.y) / 2.0;
        tempElement[2] = (predictMsg_.PredArray[i].position.z + predictMsg_.PredArray[i + 1].position.z) / 2.0;
        tempElement[3] = ((predictMsg_.PredArray[i + 1].time_stamp - timeInit).toSec() + 
                          (predictMsg_.PredArray[i].time_stamp - timeInit).toSec()) / 2.0;
        updatedPredPts.push_back(tempElement);

        tempXi = (xiPairMsg_[i].first + xiPairMsg_[i].second + xiPairMsg_[i + 1].first + xiPairMsg_[i + 1].second) / 2.0;     
        xiPts.push_back(tempXi);
    }
    
    if (!updatedPredPts.empty()) 
    {
        updatedPredPts.erase(updatedPredPts.begin());
    }

    if (!xiPts.empty()) 
    {
        xiPts.erase(xiPts.begin());
    }
}

bool TrajOptimizer::trackingDistPenalty(const Eigen::Vector3d& p,              
                                        const Eigen::Vector3d& target_p,       
                                        const double& xi,
                                        Eigen::Vector3d& gradp,
                                        double& costp) 
{ 
  double lower = (1 - 2.5 * xi) * radiusMin;
  double upper = (1 - 2.5 * xi) * radiusMax;

  upper = upper * upper; 
  lower = lower * lower;

  Eigen::Vector3d dp = (p - target_p);
  double dr2 = dp.head(2).squaredNorm();
  double dz2 = dp.z() * dp.z();

  bool ret;
  gradp.setZero();
  costp = 0;

  double pen = dr2 - upper;   
  if (pen > 0) 
  {
    double grad;
    costp += penF(pen, grad);
    gradp.head(2) += 2 * grad * dp.head(2);
    ret = true;
  } else 
  {
    pen = lower - dr2;
    if (pen > 0) 
    {
      double pen2 = pen * pen;
      gradp.head(2) -= 6 * pen2 * dp.head(2);
      costp += pen2 * pen;
      ret = true;
    }
  }

  pen = dz2 - 0.3 * 0.3;
  if (pen > 0) 
  {
    double pen2 = pen * pen;
    gradp.z() += 6 * pen2 * dp.z();
    costp += pen * pen2;
    ret = true;
  }

  gradp *= weightTD;
  costp *= weightTD;

  return ret;
}

double TrajOptimizer::penF(const double& x, double& grad) 
{
  double eps = 0.05;
  double eps2 = eps * eps;
  double eps3 = eps * eps2;
  if (x < 2 * eps) 
  {
    double x2 = x * x;
    double x3 = x * x2;
    double x4 = x2 * x2;
    grad = 12 / eps2 * x2 - 4 / eps3 * x3;
    return 4 / eps2 * x3 - x4 / eps3;
  } else 
  {
    grad = 16;
    return 16 * (x - eps);
  }
}

void TrajOptimizer::addDiscreConstraint(const Eigen::VectorXd& cur_times,      
                                        const Eigen::MatrixX3d& coeffs,        
                                        double& cost,                          
                                        Eigen::VectorXd& gradT,                
                                        Eigen::MatrixX3d& gradC)               
{   
    std::vector<Eigen::Vector4d> modifiedPredPts;          
    std::vector<double> xiPts;                             
    insertMidpoints(modifiedPredPts, xiPts);
    double totalTime = cur_times.sum();          

    Eigen::Vector3d pos, vel, acc, jer, sna;
    double s1, s2, s3, s4, s5;
    Eigen::Matrix<double, 6, 1> beta0, beta1, beta2, beta3, beta4;

    int M = modifiedPredPts.size();
    double step = 1 / M;
    Eigen::Vector3d gradDist;
    double costDist;
    Eigen::Matrix<double, 6, 3> gradTD;
    
    for (int i = 0; i < M; i++)
    {   
        Eigen::Vector3d predictPts = modifiedPredPts[i].head<3>();
        double tempXi = xiPts[i];
        double t = modifiedPredPts[i](3);                                   
        if (t > totalTime)                                                  
        {
            ROS_WARN_THROTTLE(1.0, "time t bigger than totalTime");
            break;
        }
             
        int index = locatePieceIndex(cur_times, t);                                  
        const Eigen::Matrix<double, 6, 3>& c = coeffs.block<6, 3>(index * 6, 0);     
        double rho = exp2(-3.0 * i / M);                        

        s1 = t;
        s2 = s1 * s1;
        s3 = s2 * s1;
        s4 = s2 * s2;
        s5 = s4 * s1;
        beta0(0) = 1.0, beta0(1) = s1, beta0(2) = s2, beta0(3) = s3, beta0(4) = s4, beta0(5) = s5;                            
        beta1(0) = 0.0, beta1(1) = 1.0, beta1(2) = 2.0 * s1, beta1(3) = 3.0 * s2, beta1(4) = 4.0 * s3, beta1(5) = 5.0 * s4;   
        beta2(0) = 0.0, beta2(1) = 0.0, beta2(2) = 2.0, beta2(3) = 6.0 * s1, beta2(4) = 12.0 * s2, beta2(5) = 20.0 * s3;      
        beta3(0) = 0.0, beta3(1) = 0.0, beta3(2) = 0.0, beta3(3) = 6.0, beta3(4) = 24.0 * s1, beta3(5) = 60.0 * s2;           
        beta4(0) = 0.0, beta4(1) = 0.0, beta4(2) = 0.0, beta4(3) = 0.0, beta4(4) = 24.0, beta4(5) = 120.0 * s1;               
        
        pos = c.transpose() * beta0;                                         
        vel = c.transpose() * beta1;
        acc = c.transpose() * beta2;
        jer = c.transpose() * beta3;
        sna = c.transpose() * beta4;
        
      if (trackingDistPenalty(pos, predictPts, tempXi, gradDist, costDist)) 
      {
        gradTD = beta0 * gradDist.transpose();
        gradC.block<6, 3>(index * 6, 0) += weightTD * step * gradTD;
        gradT(index) += -weightTD * rho * step * gradDist.dot(vel);
        cost += weightTD * rho * step * costDist;
      }
    
    }
}

bool TrajOptimizer::processCorridor(const PolyhedraH& hPs, 
                                    PolyhedraV& vPs)       
{
    const int sizeCorridor = hPs.size() - 1;

    vPs.clear();
    vPs.reserve(2 * sizeCorridor + 1);

    int nv;
    PolyhedronH curIH;
    PolyhedronV curIV, curIOB;

    
    for (int i = 0; i < sizeCorridor; i++)
    {
        if (!geo_utils::enumerateVs(hPs[i], curIV))
        {
            return false;
        }
 
        nv = curIV.cols();
        curIOB.resize(3, nv);
        curIOB.col(0) = curIV.col(0);
        curIOB.rightCols(nv - 1) = curIV.rightCols(nv - 1).colwise() - curIV.col(0);
        vPs.push_back(curIOB);

        curIH.resize(hPs[i].rows() + hPs[i + 1].rows(), 4);
        curIH.topRows(hPs[i].rows()) = hPs[i];
        curIH.bottomRows(hPs[i + 1].rows()) = hPs[i + 1];
        if (!geo_utils::enumerateVs(curIH, curIV))
        {
            return false;
        }
        
        nv = curIV.cols();
        curIOB.resize(3, nv);
        curIOB.col(0) = curIV.col(0);
        curIOB.rightCols(nv - 1) = curIV.rightCols(nv - 1).colwise() - curIV.col(0);
        vPs.push_back(curIOB);
    }

    if (!geo_utils::enumerateVs(hPs.back(), curIV))
    {
        return false;
    }
    nv = curIV.cols();
    curIOB.resize(3, nv);
    curIOB.col(0) = curIV.col(0);
    curIOB.rightCols(nv - 1) = curIV.rightCols(nv - 1).colwise() - curIV.col(0);
    vPs.push_back(curIOB);

    return true;
}

bool TrajOptimizer::isPointInsidePolyhedron(const Eigen::Matrix3Xd& vPolys, 
                                            const Eigen::Vector3d& point) 
{
    int numVertices = vPolys.cols();
    if (numVertices < 4) {
        std::cerr << "Not enough vertices to form a convex polyhedron!" << std::endl;
        return false;
    }
    
    for (int i = 0; i < numVertices; ++i) {
        
        Eigen::Vector3d v1 = vPolys.col(i);
        Eigen::Vector3d v2 = vPolys.col((i + 1) % numVertices);
        Eigen::Vector3d v3 = vPolys.col((i + 2) % numVertices);
         
        Eigen::Vector3d normal = (v2 - v1).cross(v3 - v1);

        Eigen::Vector3d toPoint = point - v1;
        double dotProduct = normal.dot(toPoint);

        if (dotProduct > 0) {
            return false; 
        }
    } 
    return true; 
}

void TrajOptimizer::setInitial(std::vector<path_planning::FrontEndPts>& stampWaypts,   
                               const Eigen::Matrix3Xd& newRoute,    
                               const Eigen::VectorXi& intervalNs,   
                               Eigen::Matrix3Xd &innerPoints,       
                               Eigen::VectorXd &timeAlloc)          
{   
    const int sizeM = intervalNs.size();   
    const int sizeN = intervalNs.sum();    
    
    innerPoints.resize(3, sizeN - 1);      
    timeAlloc.resize(sizeN);               
    
    Eigen::Vector3d a, b, c;
    
    for (int i = 0, j = 0, k = 0, l; i < sizeM; i++)
    {
        l = intervalNs(i);          
        a = newRoute.col(i);        
        b = newRoute.col(i + 1);    
        c = (b - a) / l;            
        timeAlloc.segment(j, l).setConstant(c.norm() / velMax);
        j += l;
        for (int m = 0; m < l; m++)
        {
            if (i > 0 || m > 0)
            {
                innerPoints.col(k++) = a + c * m;  
            }
        }
    }       
}

void TrajOptimizer::setInitialForDebug(const std::vector<Eigen::Vector3d>& wayPts,  
                                       const Eigen::VectorXi &piecesIdx,
                                       Eigen::Matrix3Xd& innerPoints,     
                                       Eigen::VectorXd& timeAlloc)        
{   
    const int sizeWaypts = wayPts.size();
    const int sizePicecs = piecesIdx.sum();

    if (sizeWaypts != sizePicecs + 1)
    {
        std::cout << "Number of waypts does not match the traj pieces" << std::endl;
        return;
    }

    innerPoints.resize(3, sizePicecs - 1);      
    timeAlloc.resize(sizePicecs);               
    
    for (int i = 1; i < sizeWaypts; i++)
    {
        if (i < sizeWaypts - 1)
        {
            innerPoints.col(i - 1) = wayPts[i];
        }
        timeAlloc[i - 1] = 0.5;
    }
}

void TrajOptimizer::visualization()
{   
    for (int i = 0; i < points.cols(); ++i) 
    {
        finalPoints.emplace_back(points.col(i));   
    }
    
    if (frontEndPts_.size() != finalPoints.size() + 2)
    {
        std::cout << "The point number does not match" << std::endl;
    }
    std::vector<Eigen::Vector3d> initialWayPoints; 
    initialWayPoints = frontEndPts_;
    if (initialWayPoints.size() > 2)                      
    {
        initialWayPoints.erase(initialWayPoints.begin()); 
        initialWayPoints.erase(initialWayPoints.end() - 1); 
    }

    initFinalPairs.clear();
    size_t min_size = initialWayPoints.size();

    for (size_t i = 0; i < min_size; ++i) {
        initFinalPairs.emplace_back(initialWayPoints[i], finalPoints[i]);
    }    
}

void TrajOptimizer::forwardT(const Eigen::VectorXd &tau, Eigen::VectorXd &T)
{
    const int sizeTau = tau.size();
    T.resize(sizeTau);
    for (int i = 0; i < sizeTau; i++)
    {
        T(i) = tau(i) > 0.0
                    ? ((0.5 * tau(i) + 1.0) * tau(i) + 1.0)
                    : 1.0 / ((0.5 * tau(i) - 1.0) * tau(i) + 1.0);
    }
    return;
}

template <typename EIGENVEC>
void TrajOptimizer::backwardT(const Eigen::VectorXd &T, EIGENVEC &tau)
{
    const int sizeT = T.size();
    tau.resize(sizeT);
    for (int i = 0; i < sizeT; i++)
    {
        tau(i) = T(i) > 1.0
                        ? (sqrt(2.0 * T(i) - 1.0) - 1.0)
                        : (1.0 - sqrt(2.0 / T(i) - 1.0));
    }
    return;
}

template <typename EIGENVEC>
void TrajOptimizer::backwardGradT(const Eigen::VectorXd &tau,
                                  const Eigen::VectorXd &gradT,
                                  EIGENVEC &gradTau)
{
    const int sizeTau = tau.size();
    gradTau.resize(sizeTau);
    double denSqrt;
    for (int i = 0; i < sizeTau; i++)
    {
        if (tau(i) > 0)
        {
            gradTau(i) = gradT(i) * (tau(i) + 1.0);
        }
        else
        {
            denSqrt = (0.5 * tau(i) - 1.0) * tau(i) + 1.0;
            gradTau(i) = gradT(i) * (1.0 - tau(i)) / (denSqrt * denSqrt);
        }
    }

    return;
}

void TrajOptimizer::forwardP(const Eigen::VectorXd &xi,
                             const Eigen::VectorXi &vIdx,
                             const PolyhedraV &vPolys,
                             Eigen::Matrix3Xd &P)
{
    const int sizeP = vIdx.size();
    P.resize(3, sizeP);
    Eigen::VectorXd q;
    for (int i = 0, j = 0, k, l; i < sizeP; i++, j += k)
    {
        l = vIdx(i);
        k = vPolys[l].cols();
        q = xi.segment(j, k).normalized().head(k - 1);
        P.col(i) = vPolys[l].rightCols(k - 1) * q.cwiseProduct(q) +
                    vPolys[l].col(0);
    }
    return;
}

double TrajOptimizer::costTinyNLS(void *ptr,
                                  const Eigen::VectorXd &xi,
                                  Eigen::VectorXd &gradXi)
{
    const int n = xi.size();
    const Eigen::Matrix3Xd &ovPoly = *(Eigen::Matrix3Xd *)ptr;

    const double sqrNormXi = xi.squaredNorm();
    const double invNormXi = 1.0 / sqrt(sqrNormXi);
    const Eigen::VectorXd unitXi = xi * invNormXi;
    const Eigen::VectorXd r = unitXi.head(n - 1);
    const Eigen::Vector3d delta = ovPoly.rightCols(n - 1) * r.cwiseProduct(r) +
                                    ovPoly.col(1) - ovPoly.col(0);

    double cost = delta.squaredNorm();
    gradXi.head(n - 1) = (ovPoly.rightCols(n - 1).transpose() * (2 * delta)).array() *
                            r.array() * 2.0;
    gradXi(n - 1) = 0.0;
    gradXi = (gradXi - unitXi.dot(gradXi) * unitXi).eval() * invNormXi;

    const double sqrNormViolation = sqrNormXi - 1.0;
    if (sqrNormViolation > 0.0)
    {
        double c = sqrNormViolation * sqrNormViolation;
        const double dc = 3.0 * c;
        c *= sqrNormViolation;
        cost += c;
        gradXi += dc * 2.0 * xi;
    }

    return cost;
}

template <typename EIGENVEC>
void TrajOptimizer::backwardP(const Eigen::Matrix3Xd &P,
                              const Eigen::VectorXi &vIdx,
                              const PolyhedraV &vPolys,
                              EIGENVEC &xi)
{
    const int sizeP = P.cols();

    double minSqrD;
    lbfgs::lbfgs_parameter_t tiny_nls_params;
    tiny_nls_params.past = 0;
    tiny_nls_params.delta = 1.0e-5;
    tiny_nls_params.g_epsilon = FLT_EPSILON;
    tiny_nls_params.max_iterations = 128;

    auto costTinyNLSWrapper = [](void* instance, const Eigen::VectorXd& xi, Eigen::VectorXd& gradXi) -> double {
        return static_cast<TrajOptimizer*>(instance)->costTinyNLS(instance, xi, gradXi);
    };

    Eigen::Matrix3Xd ovPoly;
    for (int i = 0, j = 0, k, l; i < sizeP; i++, j += k)
    {
        l = vIdx(i);
        k = vPolys[l].cols();

        ovPoly.resize(3, k + 1);
        ovPoly.col(0) = P.col(i);
        ovPoly.rightCols(k) = vPolys[l];
        Eigen::VectorXd x(k);
        x.setConstant(sqrt(1.0 / k));
        lbfgs::lbfgs_optimize(x,
                            minSqrD,
                            costTinyNLSWrapper,
                            nullptr,
                            nullptr,
                            &ovPoly,
                            tiny_nls_params);
        xi.segment(j, k) = x;
    }

    return;
}

template <typename EIGENVEC>
void TrajOptimizer::backwardGradP(const Eigen::VectorXd &xi,
                                  const Eigen::VectorXi &vIdx,
                                  const PolyhedraV &vPolys,
                                  const Eigen::Matrix3Xd &gradP,
                                  EIGENVEC &gradXi)
{
    const int sizeP = vIdx.size();
    gradXi.resize(xi.size());

    double normInv;
    Eigen::VectorXd q, gradQ, unitQ;
    for (int i = 0, j = 0, k, l; i < sizeP; i++, j += k)
    {
        l = vIdx(i);
        k = vPolys[l].cols();
        q = xi.segment(j, k);
        normInv = 1.0 / q.norm();
        unitQ = q * normInv;
        gradQ.resize(k);
        gradQ.head(k - 1) = (vPolys[l].rightCols(k - 1).transpose() * gradP.col(i)).array() *
                            unitQ.head(k - 1).array() * 2.0;
        gradQ(k - 1) = 0.0;
        gradXi.segment(j, k) = (gradQ - unitQ * unitQ.dot(gradQ)) * normInv;
    }

    return;
}

double TrajOptimizer::costDistance(void *ptr,
                      const Eigen::VectorXd &xi,
                      Eigen::VectorXd &gradXi)
{
    void **dataPtrs = (void **)ptr;
    const double &dEps = *((const double *)(dataPtrs[0]));
    const Eigen::Vector3d &ini = *((const Eigen::Vector3d *)(dataPtrs[1]));
    const Eigen::Vector3d &fin = *((const Eigen::Vector3d *)(dataPtrs[2]));
    const PolyhedraV &vPolys = *((PolyhedraV *)(dataPtrs[3]));

    double cost = 0.0;
    const int overlaps = vPolys.size() / 2;

    Eigen::Matrix3Xd gradP = Eigen::Matrix3Xd::Zero(3, overlaps);
    Eigen::Vector3d a, b, d;
    Eigen::VectorXd r;
    double smoothedDistance;
    for (int i = 0, j = 0, k = 0; i <= overlaps; i++, j += k)
    {
        a = i == 0 ? ini : b;
        if (i < overlaps)
        {
            k = vPolys[2 * i + 1].cols();
            Eigen::Map<const Eigen::VectorXd> q(xi.data() + j, k);
            r = q.normalized().head(k - 1);
            b = vPolys[2 * i + 1].rightCols(k - 1) * r.cwiseProduct(r) +
                vPolys[2 * i + 1].col(0);
        }
        else
        {
            b = fin;
        }

        d = b - a;
        smoothedDistance = sqrt(d.squaredNorm() + dEps);
        cost += smoothedDistance;

        if (i < overlaps)
        {
            gradP.col(i) += d / smoothedDistance;
        }
        if (i > 0)
        {
            gradP.col(i - 1) -= d / smoothedDistance;
        }
    }

    Eigen::VectorXd unitQ;
    double sqrNormQ, invNormQ, sqrNormViolation, c, dc;
    for (int i = 0, j = 0, k; i < overlaps; i++, j += k)
    {
        k = vPolys[2 * i + 1].cols();
        Eigen::Map<const Eigen::VectorXd> q(xi.data() + j, k);
        Eigen::Map<Eigen::VectorXd> gradQ(gradXi.data() + j, k);
        sqrNormQ = q.squaredNorm();
        invNormQ = 1.0 / sqrt(sqrNormQ);
        unitQ = q * invNormQ;
        gradQ.head(k - 1) = (vPolys[2 * i + 1].rightCols(k - 1).transpose() * gradP.col(i)).array() *
                            unitQ.head(k - 1).array() * 2.0;
        gradQ(k - 1) = 0.0;
        gradQ = (gradQ - unitQ * unitQ.dot(gradQ)).eval() * invNormQ;

        sqrNormViolation = sqrNormQ - 1.0;
        if (sqrNormViolation > 0.0)
        {
            c = sqrNormViolation * sqrNormViolation;
            dc = 3.0 * c;
            c *= sqrNormViolation;
            cost += c;
            gradQ += dc * 2.0 * q;
        }
    }

    return cost;
}

bool TrajOptimizer::smoothedL1(const double &x,    
                               const double &mu,   
                               double &f,          
                               double &df)         
{
    
    if (x < 0.0)            
    {
        return false;                   
    }                                   
    else if (x > mu)        
    {
        f = x - 0.5 * mu;
        df = 1.0;
        return true;
    }                       
    else
    {
        const double xdmu = x / mu;
        const double sqrxdmu = xdmu * xdmu;
        const double mumxd2 = mu - 0.5 * x;
        f = mumxd2 * sqrxdmu * xdmu;
        df = sqrxdmu * ((-0.5) * xdmu + 3.0 * mumxd2 / mu);
        return true;
    }
}

template <typename EIGENVEC>
void TrajOptimizer::normRetrictionLayer(const Eigen::VectorXd &xi,
                                        const Eigen::VectorXi &vIdx,
                                        const PolyhedraV &vPolys,
                                        double &cost,
                                        EIGENVEC &gradXi)
{
    const int sizeP = vIdx.size();
    gradXi.resize(xi.size());

    double sqrNormQ, sqrNormViolation, c, dc;
    Eigen::VectorXd q;
    for (int i = 0, j = 0, k; i < sizeP; i++, j += k)
    {
        k = vPolys[vIdx(i)].cols();

        q = xi.segment(j, k);
        sqrNormQ = q.squaredNorm();
        sqrNormViolation = sqrNormQ - 1.0;
        if (sqrNormViolation > 0.0)
        {
            c = sqrNormViolation * sqrNormViolation;
            dc = 3.0 * c;
            c *= sqrNormViolation;
            cost += c;
            gradXi.segment(j, k) += dc * 2.0 * q;
        }
    }

    return;
}

}    