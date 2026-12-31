// SPDX-License-Identifier: LGPL-2.0-or-later
// Copyright © EDF R&D / TELECOM ParisTech (ENST-TSI)

#pragma once

//Local
#include "PointProjectionTools.h"


namespace CCCoreLib
{
	class GenericProgressCallback;
	class GenericCloud;
	class GenericIndexedMesh;
	class GenericIndexedCloud;
	class KDTree;

	//! Common point cloud registration algorithms
	class CC_CORE_LIB_API RegistrationTools : public CCToolbox
	{
	public:

		//! Shortcut to PointProjectionTools::ScaledTransformation
		using ScaledTransformation = PointProjectionTools::Transformation;

		//! Transformation constraints
		enum TRANSFORMATION_FILTERS
		{
			SKIP_NONE			= 0,
			SKIP_RXY			= 1,
			SKIP_RYZ			= 2,
			SKIP_RXZ			= 4,
			SKIP_ROTATION		= 7,
			SKIP_TX				= 8,
			SKIP_TY				= 16,
			SKIP_TZ				= 32,
			SKIP_TRANSLATION	= 56,
		};

		//! 'Filters' a transformation by constraining it about some rotation axes and/or along some translation directions
		/**	\param inTrans input transformation
			\param transformationFilters filters to be applied on the resulting transformation at each step (experimental) - see RegistrationTools::TRANSFORMATION_FILTERS flags
			\param outTrans output transformation
		**/
		static void FilterTransformation(	const ScaledTransformation& inTrans,
											int transformationFilters,
											const CCVector3& toBeAlignedGravityCenter,
											const CCVector3& referenceGravityCenter,
											ScaledTransformation& outTrans );

		//! Computes RMS between two clouds given a transformation and a scale
		/** Warning: both clouds must have the same size (and at least 3 points)
			RMS = Sqrt ( Sum( square_norm( Pr - s*R*Pl+T ) ) / count )
			\param lCloud left cloud {Pl}
			\param rCloud right cloud {Pr}
			\param trans transformation: Pr = s.R.Pl + T
			\return RMS (or -1.0 if an error occurred)
		**/
		static double ComputeRMS(	GenericCloud* lCloud,
									GenericCloud* rCloud,
									const ScaledTransformation& trans);

	protected:

		//! ICP Registration procedure with optional scale estimation
		/** Determines the best quaternion (a couple qR|qT) and optionally
			a scale 's' (different from a priori scale Sa) to bring the cloud
			P closer to the reference cloud X (one step). Refer to the ICP
			algorithm theory for more details about this procedure, and to
			"Point Set Registration with Integrated Scale Estimation",
			Znisser et al, PRIP 2005 for the scale estimation.

				X = Sa.s.R.P + T (with Sa = s = 1 by default)

			Warning: P and X must have the same size, and must be in the same
			order (i.e. P[i] is the point equivalent to X[i] for all 'i').

			\param[in]  P the cloud to register (data)
			\param[in]  X the reference cloud (model)
			\param[in]  trans the resulting transformation
			\param[in]  adjustScale whether to estimate scale (s) as well (see jschmidt 2005)
			\param[in]  coupleWeights weights for each (Pi,Xi) couple (optional)
			\param[in]  aPrioriScale 'a priori' scale (Sa) between P and X
			\param[out] Gp optional: gravity center of the P cloud (potentially weighted)
			\param[out] Gx optional: gravity center of the X cloud (potentially weighted)
			\return success
		**/
		static bool RegistrationProcedure(	GenericCloud* P,
											GenericCloud* X,
											ScaledTransformation& trans,
											bool adjustScale = false,
											ScalarField* coupleWeights = nullptr,
											PointCoordinateType aPrioriScale = 1.0f,
											CCVector3* Gp = nullptr,
											CCVector3* Gx = nullptr);

	};

	//! Horn point cloud registration algorithm
	/** See 'Closed-form solution of absolute orientation using unit quaternions', B.K.P. Horn, 1987.
	**/
	class CC_CORE_LIB_API HornRegistrationTools : public RegistrationTools
	{
	public:

		//! Returns the transformation (scale + transformation) between two sets of (unordered) points
		/** \warning Both clouds must have the same size (and at least 3 points)
			\param[in] toBeAlignedPoints the points to be aligned
			\param[in] referencePoints the fixed/static points
			\param[out] trans resulting transformation: Pr = s.R.Pl + T
			\param[in] fixedScale force scale parameter to 1.0
			\return success
		**/
		static bool FindAbsoluteOrientation(GenericCloud* toBeAlignedPoints,
											GenericCloud* referencePoints,
											ScaledTransformation& trans,
											bool fixedScale = false);
	};

	//! ICP point cloud registration algorithm (Besl et al.).
	class CC_CORE_LIB_API ICPRegistrationTools : public RegistrationTools
	{
	public:

		//! Convergence control method
		enum CONVERGENCE_TYPE
		{
			MAX_ERROR_CONVERGENCE	= 0,
			MAX_ITER_CONVERGENCE	= 1,
		};

		//! Errors
		enum RESULT_TYPE
		{
			ICP_NOTHING_TO_DO				= 0,
			ICP_APPLY_TRANSFO				= 1,
			ICP_ERROR						= 100,
			//all errors should be greater than ICP_ERROR
			ICP_ERROR_REGISTRATION_STEP		= 101,
			ICP_ERROR_DIST_COMPUTATION		= 102,
			ICP_ERROR_NOT_ENOUGH_MEMORY		= 103,
			ICP_ERROR_CANCELED_BY_USER		= 104,
			ICP_ERROR_INVALID_INPUT			= 105,
		};

		//! Normals matching method
		enum NORMALS_MATCHING
		{
			NO_NORMAL				= 0,
			OPPOSITE_NORMALS		= 1,
			SAME_SIDE_NORMALS		= 2,
			DOUBLE_SIDED_NORMALS	= 3
		};

		//! Error metric minimized at each iteration
		/** References:
			- Y. Chen and G. Medioni, "Object modelling by registration of multiple range images",
			  Image and Vision Computing, 10(3), pp. 145-155, 1992 (point-to-plane metric)
			- K.-L. Low, "Linear Least-Squares Optimization for Point-to-Plane ICP Surface Registration",
			  Technical Report TR04-004, University of North Carolina at Chapel Hill, 2004 (linearization of each step)
		**/
		enum ERROR_METRIC
		{
			POINT_TO_POINT	= 0,	//!< distances between the data points and their closest points on the model (Besl & McKay)
			POINT_TO_PLANE	= 1,	//!< distances between the data points and the tangent planes at their closest points on the model (Chen & Medioni)
		};

		//! Robust weighting of the couples, depending on their residual (M-estimators)
		/** The weights are updated at each iteration (iteratively reweighted least squares). They depend on the residuals
			divided by a robust estimation of their scale (1.4826 x the median absolute residual), with the usual tuning
			constants (95% efficiency for Gaussian noise): 1.345 (Huber), 2.3849 (Cauchy) and 4.685 (Tukey).
			References:
			- Z. Zhang, "Parameter estimation techniques: a tutorial with application to conic fitting",
			  Image and Vision Computing, 15(1), pp. 59-76, 1997 (M-estimators, tuning constants, robust scale)
			- P. Babin, P. Giguère and F. Pomerleau, "Analysis of Robust Functions for Registration Algorithms",
			  IEEE International Conference on Robotics and Automation (ICRA), 2019 (robust functions for ICP)
		**/
		enum ROBUST_WEIGHTING
		{
			NO_ROBUST_WEIGHTING	= 0,
			HUBER_WEIGHTING		= 1,	//!< mild: the weight decreases slowly for the largest residuals
			CAUCHY_WEIGHTING	= 2,	//!< medium
			TUKEY_WEIGHTING		= 3,	//!< strong: the couples with a large residual are ignored
		};

		//! ICP Parameters
		struct Parameters
		{
			Parameters()
				: convType(MAX_ERROR_CONVERGENCE)
				, minRMSDecrease(1.0e-5)
				, nbMaxIterations(20)
				, adjustScale(false)
				, minScale(std::numeric_limits<double>::quiet_NaN())
				, maxScale(std::numeric_limits<double>::quiet_NaN())
				, filterOutFarthestPoints(false)
				, samplingLimit(50000)
				, finalOverlapRatio(1.0)
				, modelWeights(nullptr)
				, dataWeights(nullptr)
				, transformationFilters(SKIP_NONE)
				, maxThreadCount(0)
				, useC2MSignedDistances(false)
				, robustC2MSignedDistances(true)
				, normalsMatching(NO_NORMAL)
				, errorMetric(POINT_TO_POINT)
				, robustWeighting(NO_ROBUST_WEIGHTING)
				, useSamplingSeed(false)
				, samplingSeed(0)
			{}

			//! Convergence type
			CONVERGENCE_TYPE convType;

			//! The minimum error (RMS) reduction between two consecutive steps to continue process (ignored if convType is not MAX_ERROR_CONVERGENCE)
			double minRMSDecrease;

			//! The maximum number of iteration (ignored if convType is not MAX_ITER_CONVERGENCE)
			unsigned nbMaxIterations;

			//! Whether to release the scale parameter during the registration procedure or not
			bool adjustScale;

			//! Min scale (if adjustScale is true - NaN if no minimum boundary)
			double minScale;

			//! Max scale (if adjustScale is true - NaN if no maximum boundary)
			double maxScale;

			//! If true, the algorithm will automatically ignore farthest points from the reference, for better convergence
			bool filterOutFarthestPoints;

			//! Maximum number of points per cloud (they are randomly resampled below this limit otherwise)
			unsigned samplingLimit;

			//! Theoretical overlap ratio (at each iteration, only this percentage (between 0 and 1) will be used for registration
			double finalOverlapRatio;

			//! Weights for model points (i.e. only if the model entity is a cloud) (optional)
			ScalarField::Shared modelWeights;

			//! Weights for data points (optional)
			ScalarField::Shared dataWeights;

			//! Filters to be applied on the resulting transformation at each step (experimental) - see RegistrationTools::TRANSFORMATION_FILTERS flags
			int transformationFilters;

			//! Maximum number of threads to use (0 = max)
			int maxThreadCount;

			//! Whether to compute signed C2M distances.
			/** Useful when registering a cloud with a mesh AND partial overlap, to move the cloud towards the outside of the mesh
			**/
			bool useC2MSignedDistances;

			//! Whether to compute robust signed C2M distances.
			bool robustC2MSignedDistances;

			//! Normals matching method
			NORMALS_MATCHING normalsMatching;

			//! Error metric minimized at each iteration
			/** The point-to-plane metric converges in fewer iterations and more precisely on smooth surfaces,
				as the points can slide along the surface. It needs normals on the model cloud (with a model mesh,
				the normals of the triangles are used). It can't be combined with adjustScale.
				The RMS is then computed with the point-to-plane distances.
				See ERROR_METRIC for the references.
			**/
			ERROR_METRIC errorMetric;

			//! Robust weighting of the couples
			/** At each iteration, each couple is weighted depending on its residual (point-to-point or point-to-plane
				distance) compared to the median residual, so that the outliers (noise, parts that don't overlap,
				moving objects, etc.) have less influence on the registration.
				See ROBUST_WEIGHTING for the method and the references.
			**/
			ROBUST_WEIGHTING robustWeighting;

			//! Whether to use samplingSeed for the random resampling of the clouds (see samplingLimit)
			/** If false, a new random seed is drawn at each call, and the result can slightly change from one call to the next.
			**/
			bool useSamplingSeed;

			//! Seed for the random resampling of the clouds (ignored if useSamplingSeed is false)
			unsigned samplingSeed;
		};

		//! Registers two clouds or a cloud and a mesh
		/** This method implements the ICP algorithm (Besl et al.) with various improvements (random sampling, optional weights, normals matching, etc.).
			\warning Be sure to activate an INPUT/OUTPUT scalar field on the point cloud.
			\warning The mesh is always the reference/model entity.
			\param modelCloud the reference cloud or the vertices of the reference mesh --> won't move
			\param modelMesh the reference mesh (optional) --> won't move
			\param dataCloud the cloud to register --> will move
			\param params ICP parameters
			\param[out] totalTrans the resulting transformation (once the algorithm has converged)
			\param[out] finalRMS final error (RMS)
			\param[out] finalPointCount number of points used to compute the final RMS
			\param progressCb the client application can get some notification of the process progress through this callback mechanism (see GenericProgressCallback)
			\return algorithm result
		**/
		static RESULT_TYPE Register(	GenericIndexedCloudPersist* modelCloud,
										GenericIndexedMesh* modelMesh,
										GenericIndexedCloudPersist* dataCloud,
										const Parameters& params,
										ScaledTransformation& totalTrans,
										double& finalRMS,
										unsigned& finalPointCount,
										GenericProgressCallback* progressCb = nullptr);

	protected:

		//! Point-to-plane registration procedure (one linearized step)
		/** Determines the rigid transformation that minimizes the sum of the (weighted) squared distances
			between the transformed data points P[i] and the planes going through X[i] with normal N[i].
			The couples with an invalid normal, or a null or invalid weight, are ignored. The motions that
			the couples can't determine (e.g. sliding along a plane) are left null.
			\param[in]  P the cloud to register (data)
			\param[in]  X the closest points on the reference (model)
			\param[in]  N the unit normals of the reference at the closest points
			\param[out] trans the resulting (rigid) transformation
			\param[in]  coupleWeights weights for each (Pi,Xi) couple (optional)
			\param[in]  transformationFilters constraints on the transformation (see RegistrationTools::TRANSFORMATION_FILTERS)
			\return success
			\warning may throw std::bad_alloc (caught by Register)
		**/
		static bool PointToPlaneRegistrationProcedure(	GenericIndexedCloud* P,
														GenericIndexedCloud* X,
														const std::vector<CCVector3>& N,
														ScaledTransformation& trans,
														const ScalarField* coupleWeights = nullptr,
														int transformationFilters = SKIP_NONE);

		//! Computes the robust weights of the couples from their residuals
		/** \param[in]  residuals the residual of each couple (NaN if invalid)
			\param[in]  method the robust weighting method
			\param[out] weights the weight of each couple (0 if invalid)
			\return the scale of the residuals (or 0 if it couldn't be determined, in which case all the valid couples get a weight of 1)
			\warning may throw std::bad_alloc (caught by Register)
		**/
		static double ComputeRobustWeights(	const std::vector<ScalarType>& residuals,
											ROBUST_WEIGHTING method,
											std::vector<ScalarType>& weights);
	};


	//! Four Points Congruent Sets (4PCS) registration algorithm (Dror Aiger, Niloy J. Mitra, Daniel Cohen-Or)
	class CC_CORE_LIB_API FPCSRegistrationTools : public RegistrationTools
	{
	public:
		//! Registers two point clouds
		/** Implements the 4 Points Congruent Sets Algorithm (Dror Aiger, Niloy J. Mitra, Daniel Cohen-Or
			\param modelCloud the reference cloud (won't move)
			\param dataCloud the cloud to register (will move)
			\param transform the resulting transformation (output)
			\param delta maximal distance to the reference cloud for the data points to be considered as registered
			\param beta is used for bases selection (error tolerance)
			\param overlap estimation of the two clouds overlap rate
			\param nbBases number of iteration for the algorithm
			\param nbTries number of tries to find a base in the reference cloud
			\param progressCb the client application can get some notification of the process progress through this callback mechanism (see GenericProgressCallback)
			\param nbMaxCandidates if>0, maximal number of candidate bases allowed for each step. Otherwise the number of candidates is not bounded
			\return false: failure ; true: success.
		**/
		static bool RegisterClouds(	GenericIndexedCloud* modelCloud,
									GenericIndexedCloud* dataCloud,
									ScaledTransformation& transform,
									ScalarType delta,
									ScalarType beta,
									PointCoordinateType overlap,
									unsigned nbBases,
									unsigned nbTries,
									GenericProgressCallback* progressCb = nullptr,
									unsigned nbMaxCandidates = 0);

	protected:

		//! FCPS base
		struct Base
		{
			unsigned a, b, c, d;
			void init(unsigned _a, unsigned _b, unsigned _c, unsigned _d) { a = _a; b = _b; c = _c; d = _d; }
			void copy(const struct Base& _b) {init(_b.a, _b.b, _b.c, _b.d);}
			unsigned getIndex(unsigned i) { if (i == 0) return a; if (i == 1) return b; if (i == 2) return c; if (i == 3) return d; return 0; }
		};

		//! Randomly finds a 4 points base in a cloud
		/** \param cloud the point cloud in which we want to find a base
			\param overlap estimation of the overlap rate
			\param nbTries the maximum number of tries to find a base
			\param base the resulting base
			\return false: failure ; true: success
		**/
		static bool FindBase(	GenericIndexedCloud* cloud,
								PointCoordinateType overlap,
								unsigned nbTries,
								Base &base);

		/*! Find bases which are congruent to a specified 4 points base
			\param tree the KD-tree build from data cloud
			\param delta used for the tolerance when searching for congruent bases
			\param base the reference base made of 4 points
			\param results the resulting bases
			\return the number of bases found (number of element in the results array) or -1 is a problem occurred
		**/
		static int FindCongruentBases(	KDTree* tree,
										ScalarType delta,
										const CCVector3* base[4],
		std::vector<Base>& results);

		//! Registration score computation function
		/**!
			\param modelTree KD-tree containing the model point cloud
			\param dataCloud data point cloud
			\param dataToModel transformation that, applied to data points, register model and data clouds
			\param delta tolerance above which data points are not counted (if a point is less than delta-apart from the model cloud, then it is counted)
			\return the number of data points which are distance-apart from the model cloud
		**/
		static unsigned ComputeRegistrationScore(	KDTree *modelTree,
													GenericIndexedCloud *dataCloud,
													ScalarType delta,
													const ScaledTransformation& dataToModel);

		//! Find the 3D pseudo intersection between two lines
		/** This function finds the 3D point which is the nearest from the both lines (when this point is unique, i.e. when
			the lines are not parallel)
			\param p0 first of the two distinct points defining the first line (lying on the line)
			\param p1 second of the two distinct points defining the first line (lying on the line)
			\param p2 first of the two distinct points defining the second line
			\param p3 first of the two distinct points defining the second line
			\param inter [out] is the computed intersection (function output)
			\param lambda [out] coeff such that p0+lambda(p1-p0) is the point of [p0, p1] which is the nearest from [p2, p3]
			\param mu [out] coeff such that p2+mu(p3-p2) is the point of [p2, p3] which is the nearest from [p0, p1]
			\return false: no intersection was found (lines may be parallel); true: inter is the pseudo intersection
		**/
		static bool LinesIntersections(	const CCVector3 &p0,
										const CCVector3 &p1,
										const CCVector3 &p2,
										const CCVector3 &p3,
										CCVector3 &inter,
										PointCoordinateType& lambda,
										PointCoordinateType& mu);

		/**!function to keep only the N best candidates bases (by comparison with the reference base invariants)
			Let B1 and B2 be 2 candidates, R be the reference, B1 and B2 aligned with R.
			B1 is better than B2 if the distance between B1 and R points is smaller than distance between B2 and R points.
			This function also computes and store the rigid transforms that align candidates with reference base
			\param modelCloud the model point cloud to work on
			\param dataCloud the data point cloud to work on
			\param reference reference base
			\param candidates array of candidates bases. At the end of the function, this array contains the nbMaxBases best candidates only
			\param nbMaxCandidates maximal number of candidates allowed (if 0, number of candidates is not bounded)
			\param transforms array of rigid transforms that align candidates bases with the reference base
			\return false if something went wrong
		**/
		static bool FilterCandidates(	GenericIndexedCloud *modelCloud,
										GenericIndexedCloud *dataCloud,
										Base& reference,
										std::vector<Base>& candidates,
										unsigned nbMaxCandidates,
										std::vector<ScaledTransformation>& transforms);
	};
}
