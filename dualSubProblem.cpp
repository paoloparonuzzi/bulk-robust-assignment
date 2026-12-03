//
// Dual subproblem (4) for B-LP-MW (algorithm 5) and B-LP-opt (algorithm 6).
//

#include "Problem.h"

using namespace std;

// Builds problem (4) for every scenario.
void Problem::buildDualSubProblems(){

	// GRBModel has no move constructor: if the vector reallocated, the models already built would be copied and
	// the GRBVar handles stored in dPiU, dPiW and dLam would refer to the destroyed copies.
	dualSub.reserve(nScenario);
	dPiU.resize(nScenario);
	dPiW.resize(nScenario);
	dLam.resize(nScenario);
	inE.resize(nScenario);
	lamCut.assign(nVertex, vector<double>(nVertex, 0.0));
	for(int i = 0; i < nScenario; i++){
		dualSub.emplace_back(env);
		buildDualSubProblem(i);
	}
}

// Problem (4) for scenario i, the dual of the maximum matching problem (3):
//   min  sum_u piU_u + sum_w piW_w + sum_{(u,w) in E^i} zVal_uw lam_uw
//   s.t. piU_u + piW_w + lam_uw >= 1      for (u,w) in E^i
//        piU, piW, lam >= 0
// zVal appears only in the objective: the model is built once and each separation changes the objective of lam.
void Problem::buildDualSubProblem(int i){

	GRBModel& m = dualSub[i];

	inE[i].assign(nVertex, vector<char>(nVertex, 1));
	for(auto e : scenarioUnsafeEdge[i])
		inE[i][e.u][e.w] = 0;

	dPiU[i].resize(nVertex);
	dPiW[i].resize(nVertex);
	dLam[i].assign(nVertex, vector<GRBVar>(nVertex));
	for(int u = 0; u < nVertex; u++)
		dPiU[i][u] = m.addVar(0.0, GRB_INFINITY, 1.0, GRB_CONTINUOUS, "piU_" + to_string(u));
	for(int w = 0; w < nVertex; w++)
		dPiW[i][w] = m.addVar(0.0, GRB_INFINITY, 1.0, GRB_CONTINUOUS, "piW_" + to_string(w));
	for(int u = 0; u < nVertex; u++)
		for(int w = 0; w < nVertex; w++)
			if(inE[i][u][w])
				dLam[i][u][w] = m.addVar(0.0, GRB_INFINITY, 0.0, GRB_CONTINUOUS,
				                         "lam_" + to_string(u) + "_" + to_string(w));
	m.update();

	for(int u = 0; u < nVertex; u++)
		for(int w = 0; w < nVertex; w++)
			if(inE[i][u][w])
				m.addConstr(dPiU[i][u] + dPiW[i][w] + dLam[i][u][w] >= 1, "D_" + to_string(u) + "_" + to_string(w));

	m.set(GRB_IntParam_OutputFlag, 0);
	m.set(GRB_IntParam_Threads, 1);
	// The feasible region does not change between separations, so the previous solution stays feasible and the
	// primal simplex restarts from it. Fixing the method also makes the cut of B-LP-opt reproducible.
	m.set(GRB_IntParam_Method, GRB_METHOD_PRIMAL);
	m.update();
}

// Separation of a feasibility cut for scenario i at zVal.
// Step 1: solve (4) with objective in zVal. Its optimal value phi is the maximum matching of problem (3), so the
// scenario is satisfied if phi >= N. Otherwise every optimal solution (pi, lam) of (4) gives the cut
//   sum_{(u,w) in E^i} lam_uw z_uw >= N - sum pi           (family (9)),
// violated by N - phi.
// B-LP-opt (mw = false) uses the optimal solution returned by Gurobi.
// B-LP-MW (mw = true), step 2: among the optimal solutions of step 1, take the one of minimum objective at the core
// point z0 = corePoint on every edge (Magnanti and Wong, 1981). The resulting cut is Pareto-optimal.
// The cut is written in lamCut and sumPiCut.
bool Problem::separateDual(int i, const vector<vector<double>>& zVal, bool mw){

	GRBModel& m = dualSub[i];

	// step 1; the LP can return z values slightly below 0, which would make (4) unbounded
	for(int u = 0; u < nVertex; u++)
		for(int w = 0; w < nVertex; w++)
			if(inE[i][u][w])
				dLam[i][u][w].set(GRB_DoubleAttr_Obj, max(0.0, zVal[u][w]));
	m.optimize();
	if(m.get(GRB_IntAttr_Status) != GRB_OPTIMAL)
		throw runtime_error("dual subproblem " + to_string(i) + ": status " + to_string(m.get(GRB_IntAttr_Status)));
	double phi = m.get(GRB_DoubleAttr_ObjVal);
	if(phi >= nVertex - tol)
		return false;

	auto readCut = [&](){
		sumPiCut = 0.0;
		for(int u = 0; u < nVertex; u++)
			sumPiCut += dPiU[i][u].get(GRB_DoubleAttr_X);
		for(int w = 0; w < nVertex; w++)
			sumPiCut += dPiW[i][w].get(GRB_DoubleAttr_X);
		for(int u = 0; u < nVertex; u++)
			for(int w = 0; w < nVertex; w++)
				lamCut[u][w] = inE[i][u][w] ? dLam[i][u][w].get(GRB_DoubleAttr_X) : 0.0;
	};

	if(!mw){
		readCut();
		return true;
	}

	// step 2: the constraint "objective at zVal <= phi" keeps only the optimal solutions of step 1.
	// No tolerance is added to phi: with phi + 1e-6 the simplex can stop at a vertex just outside the optimal face,
	// and the cut gets fractional coefficients.
	GRBLinExpr face = 0;
	for(int u = 0; u < nVertex; u++)
		face += dPiU[i][u];
	for(int w = 0; w < nVertex; w++)
		face += dPiW[i][w];
	for(int u = 0; u < nVertex; u++)
		for(int w = 0; w < nVertex; w++)
			if(inE[i][u][w]){
				if(zVal[u][w] > 0)
					face += zVal[u][w] * dLam[i][u][w];
				dLam[i][u][w].set(GRB_DoubleAttr_Obj, corePoint);
			}
	GRBConstr faceCon = m.addConstr(face <= phi, "face");
	m.optimize();
	if(m.get(GRB_IntAttr_Status) == GRB_OPTIMAL){
		readCut();
		m.remove(faceCon);
		return true;
	}

	// numerical trouble in step 2: use the cut of step 1
	nFallbackMW++;
	m.remove(faceCon);
	for(int u = 0; u < nVertex; u++)
		for(int w = 0; w < nVertex; w++)
			if(inE[i][u][w])
				dLam[i][u][w].set(GRB_DoubleAttr_Obj, max(0.0, zVal[u][w]));
	m.optimize();
	if(m.get(GRB_IntAttr_Status) != GRB_OPTIMAL)
		throw runtime_error("dual subproblem " + to_string(i) + ": status " + to_string(m.get(GRB_IntAttr_Status)));
	readCut();
	return true;
}

// The same cut for the branch-and-cut (BendersCut.cpp), written in expr as expr >= 0.
bool Problem::buildFeasCutDual(int i, vector<vector<double>>& zVal){

	if(!separateDual(i, zVal, algorithm == 5))
		return false;
	for(int u = 0; u < nVertex; u++)
		for(int w = 0; w < nVertex; w++)
			if(lamCut[u][w] > 1e-9)
				expr += lamCut[u][w] * getZ(u, w);
	expr -= nVertex - sumPiCut;
	return true;
}
