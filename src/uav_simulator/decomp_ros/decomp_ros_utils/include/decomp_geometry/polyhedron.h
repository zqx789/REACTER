/**
 * @file polygon.h
 * @brief Polygon class
 */

#ifndef DECOMP_POLYGON_H
#define DECOMP_POLYGON_H

#include <decomp_basis/data_type.h>

///Hyperplane class
template <int Dim>
struct Hyperplane {
  Hyperplane() {}
  //n_:法向量,p_:超平面上一点
  Hyperplane(const Vecf<Dim>& p, const Vecf<Dim>& n) : p_(p), n_(n) {}       //Vecf = Eigen::Matrix <double,N,1>

  /// Calculate the signed distance from point,计算任意一点pt到超平面的距离,带符号
  decimal_t signed_dist(const Vecf<Dim>& pt) const {
    return n_.dot(pt - p_);
  }

  /// Calculate the distance from point，单纯计算距离，不带符号
  decimal_t dist(const Vecf<Dim>& pt) const {
    return std::abs(signed_dist(pt));
  }

  /// Point on the plane
  Vecf<Dim> p_;
  /// Normal of the plane, directional
  Vecf<Dim> n_;
};

///Hyperplane2D: first is the point on the hyperplane, second is the normal
typedef Hyperplane<2> Hyperplane2D;
///Hyperplane3D: first is the point on the hyperplane, second is the normal
typedef Hyperplane<3> Hyperplane3D;


///Polyhedron class
template <int Dim>
struct Polyhedron {
  //Null constructor
  Polyhedron() {}

  //Construct from Hyperplane array,vec_E--> std::vector()
  Polyhedron(const vec_E<Hyperplane<Dim>>& vs) : vs_(vs) {}

  //Append Hyperplane(add hyperplane),将一个超平面加入到Polydron中
  void add(const Hyperplane<Dim>& v) {
    vs_.push_back(v);
  }

  // Check if the point is inside polyhedron, non-exclusive
  //判断一个点是否位于多面体中,判断依据：依次判断点pt和每个超平面v的关系，如果pt到超平面的距离大于0(即pt-p_与n_夹角小于90°)，则pt与n_位于同一侧；则pt肯定不位于多面体内部
  bool inside(const Vecf<Dim>& pt) const {
    for (const auto& v : vs_) {
      if (v.signed_dist(pt) > epsilon_) {   //epsilon_=0
        //printf("rejected pt: (%f, %f), d: %f\n",pt(0), pt(1), v.signed_dist(pt));
        return false;
      }
    }
    return true;
  }

  // Calculate points inside polyhedron,non-exclusive
  // 给定一系列点，看这些点中哪个是在多面体内部，并返回内部点的数组
  vec_Vecf<Dim> points_inside(const vec_Vecf<Dim> &O) const {                 // std::vector<Eigen::Matrix<double, N, 1>>
    vec_Vecf<Dim> new_O;
    for (const auto &it : O) {
      if (inside(it))
        new_O.push_back(it);
    }
    return new_O;
  }

  /// Calculate normals, used for visualization
  //把一个多面体所有超平面的point和法向量存在一个数组里，用于可视化
  vec_E<std::pair<Vecf<Dim>, Vecf<Dim>>> cal_normals() const {
    vec_E<std::pair<Vecf<Dim>, Vecf<Dim>>> ns(vs_.size());
    for (size_t i = 0; i < vs_.size(); i++)
      ns[i] = std::make_pair(vs_[i].p_, vs_[i].n_); // fist is point, second is normal
    return ns;
  }

  /// Get the hyperplane array
  vec_E<Hyperplane<Dim>> hyperplanes() const {
    return vs_;
  }

  /// Hyperplane array
  vec_E<Hyperplane<Dim>> vs_; // normal must go outside

};

///Polyhedron2D, consists of 2D hyperplane
typedef Polyhedron<2> Polyhedron2D;
///Polyhedron3D, consists of 3D hyperplane
typedef Polyhedron<3> Polyhedron3D;

///[A, b] for \f$Ax < b\f$，此部分内容讲的是如何将SFC转换为线性不等式约束，最终就是为了求出A和b
template <int Dim>
struct LinearConstraint {
  ///Null constructor
  LinearConstraint() {}
  /// Construct from \f$A, b\f$ directly, s.t \f$Ax < b\f$
  LinearConstraint(const MatDNf<Dim>& A, const VecDf& b) : A_(A), b_(b) {}
  /**
   * @brief Construct from a inside point and hyperplane array
   * 根据一个点和多面体的多个超平面确定出约束方程
   * @param p0 point that is inside
   * @param vs hyperplane array, normal should go outside
   */
  //根据一个点p0和一个超平面，确定线性约束区域；
  // A = [ n11 n12 n13       x = [ x1           b = [ b1
  //       n21 n22 n23             x2                 b2
  //       n31 n32 n33             x3]                b3
  //       n41 n42 n43]                               b4]
	LinearConstraint(const Vecf<Dim> p0, const vec_E<Hyperplane<Dim>>& vs) {  //有多少个半平面就有多少个线性约束方程,vs的size即为超平面的个数,也就是矩阵A的行数
		const unsigned int size = vs.size();
		MatDNf<Dim> A(size, Dim);
		VecDf b(size);

		for (unsigned int i = 0; i < size; i++) {
			auto n = vs[i].n_;
			decimal_t c = vs[i].p_.dot(n);
			if (n.dot(p0) - c > 0) {         //如果p0和法线位于同一侧，
				n = -n;
				c = -c;
			}
			A.row(i) = n;
			b(i) = c;
		}

		A_ = A;
		b_ = b;
	}

  /// Check if the point is inside polyhedron using linear constraint，如果对所有超平面满足Ax<b,则在多面体里面；否则有一个不满足，即不在里面；
  bool inside(const Vecf<Dim> &pt) {
    VecDf d = A_ * pt - b_;
    for (unsigned int i = 0; i < d.rows(); i++) {
      if (d(i) > 0)
        return false;
    }
    return true;
  }

  /// Get \f$A\f$ matrix
  MatDNf<Dim> A() const { return A_; }

  /// Get \f$b\f$ matrix
  VecDf b() const { return b_; }

  MatDNf<Dim> A_;
  VecDf b_;
};

///LinearConstraint 2D
typedef LinearConstraint<2> LinearConstraint2D;
///LinearConstraint 3D
typedef LinearConstraint<3> LinearConstraint3D;

#endif
