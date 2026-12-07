#include <pointmatcher/PointMatcher.h>
#include <pybind11/eigen.h>
#include <pybind11/numpy.h>
#include <pybind11/pybind11.h>
#include <Eigen/Dense>
#include <fstream>
#include <string>

namespace py = pybind11;
typedef PointMatcher<float> PM;
typedef PM::Matrix Matrix;
typedef PM::IntMatrix IntMatrix;
typedef PM::DataPoints DP;
typedef std::shared_ptr<PM::DataPoints> DPPtr;

// Descriptor that carries per-point class probabilities (one column per class,
// background first) through libpointmatcher.
static const char *kClassProb = "class_prob";

DPPtr fromEigen(const Matrix &mat)
{
  DP::Labels labels;
  labels.push_back(DP::Label("x", 1));
  labels.push_back(DP::Label("y", 1));
  if (mat.cols() == 3)
    labels.push_back(DP::Label("z", 1));
  labels.push_back(DP::Label("pad", 1));

  Matrix padded_mat = Matrix::Ones(labels.size(), mat.rows());
  padded_mat.block(0, 0, labels.size() - 1, mat.rows()) = mat.transpose();

  DPPtr pc(new DP(padded_mat, labels));
  return pc;
}

DPPtr fromEigen(const Matrix &mat, const Matrix &desc)
{
  DP::Labels labels;
  labels.push_back(DP::Label("x", 1));
  labels.push_back(DP::Label("y", 1));
  if (mat.cols() == 3)
    labels.push_back(DP::Label("z", 1));
  labels.push_back(DP::Label("pad", 1));

  Matrix padded_mat = Matrix::Ones(labels.size(), mat.rows());
  padded_mat.block(0, 0, labels.size() - 1, mat.rows()) = mat.transpose();

  DP::Labels desc_labels;
  for (int col = 0; col < desc.cols(); ++col)
    desc_labels.push_back(DP::Label("desc" + std::to_string(col), 1));

  DPPtr pc(new DP(padded_mat, labels, desc.transpose(), desc_labels));
  return pc;
}

// Points plus one multi-dimensional "class_prob" descriptor (N x C).
DPPtr fromEigenClassProb(const Matrix &mat, const Matrix &prob)
{
  if (prob.rows() != mat.rows())
    throw std::invalid_argument("class probabilities must have one row per point");
  DPPtr pc = fromEigen(mat);
  pc->addDescriptor(kClassProb, prob.transpose());
  return pc;
}

// Weight of a match (reading i, reference j) = probability that the two points
// belong to the same class, sum_c p_i(c) p_j(c). libpointmatcher multiplies the
// weights of every outlier filter in the chain, so this composes with the
// distance filters of icp.yaml instead of replacing them, and the
// point-to-point minimiser then solves the weighted problem.
// Invalid matches keep weight 1: the distance filters already zero them.
struct ClassAgreementOutlierFilter : public PM::OutlierFilter
{
  ClassAgreementOutlierFilter() : PM::OutlierFilter() {}

  PM::OutlierWeights compute(const DP &filteredReading, const DP &filteredReference,
                             const PM::Matches &input) override
  {
    PM::OutlierWeights w = PM::OutlierWeights::Ones(input.ids.rows(), input.ids.cols());
    if (!filteredReading.descriptorExists(kClassProb) ||
        !filteredReference.descriptorExists(kClassProb))
      return w;
    const auto pr = filteredReading.getDescriptorViewByName(kClassProb);
    const auto pf = filteredReference.getDescriptorViewByName(kClassProb);
    if (pr.rows() != pf.rows())
      throw std::invalid_argument("reading and reference class_prob have different class counts");
    for (int i = 0; i < input.ids.cols(); ++i)
    {
      for (int k = 0; k < input.ids.rows(); ++k)
      {
        const int j = input.ids(k, i);
        if (j == PM::Matches::InvalidId || j < 0 || j >= pf.cols())
          continue;
        w(k, i) = pr.col(i).dot(pf.col(j));
      }
    }
    return w;
  }
};

// Appends a filter to an ICP chain for the duration of one call and removes it
// again on every exit path, so the chain loadFromYaml built is left unchanged.
struct ScopedOutlierFilter
{
  PM::ICP &icp;
  explicit ScopedOutlierFilter(PM::ICP &icp_, std::shared_ptr<PM::OutlierFilter> f) : icp(icp_)
  {
    icp.outlierFilters.push_back(f);
  }
  ~ScopedOutlierFilter() { icp.outlierFilters.pop_back(); }
};

Matrix downsample(const Matrix &mat_in, float resolution)
{
  if (mat_in.rows() == 0)
    return mat_in;

  PointMatcherSupport::Parametrizable::Parameters params;
  params["maxSizeByNode"] = std::to_string(resolution);
  params["samplingMethod"] = "3";
  std::shared_ptr<PM::DataPointsFilter> filter =
      PM::get().DataPointsFilterRegistrar.create("OctreeGridDataPointsFilter", params);
  DPPtr cloud_in = fromEigen(mat_in);
  filter->inPlaceFilter(*cloud_in);
  // std::cout << "hi" << std::endl;
  return cloud_in->features.topRows(mat_in.cols()).transpose();
  // return mat_in;
}

std::pair<Matrix, Matrix> downsample(const Matrix &mat_in, const Matrix &desc_in, float resolution)
{
  if (mat_in.rows() == 0)
    return std::make_pair(mat_in, desc_in);

  PointMatcherSupport::Parametrizable::Parameters params;
  params["maxSizeByNode"] = std::to_string(resolution);
  params["samplingMethod"] = "3";
  std::shared_ptr<PM::DataPointsFilter> filter =
      PM::get().DataPointsFilterRegistrar.create("OctreeGridDataPointsFilter", params);
  DPPtr cloud_in = fromEigen(mat_in, desc_in);
  filter->inPlaceFilter(*cloud_in);

  Matrix mat_out = cloud_in->features.topRows(mat_in.cols()).transpose();
  Matrix desc_out = cloud_in->descriptors.transpose();
  return std::make_pair(mat_out, desc_out);
}

std::pair<IntMatrix, Matrix> match(const Matrix &mat_ref, const Matrix &mat_in, int knn, float max_dist)
{
  PointMatcherSupport::Parametrizable::Parameters params;
  params["knn"] = std::to_string(knn);
  params["maxDist"] = std::to_string(max_dist);
  std::shared_ptr<PM::Matcher> matcher = PM::get().MatcherRegistrar.create("KDTreeMatcher", params);

  DPPtr cloud_ref = fromEigen(mat_ref);
  DPPtr cloud_in = fromEigen(mat_in);

  matcher->init(*cloud_ref);
  PM::Matches matches = matcher->findClosests(*cloud_in);
  return std::make_pair(matches.ids, matches.dists);
}

PYBIND11_MODULE(pcl, m)
{
  m.def("downsample", (Matrix(*)(const Matrix &, float)) & downsample);
  m.def("downsample", (std::pair<Matrix, Matrix>(*)(const Matrix &, const Matrix &, float)) & downsample);
  m.def("match", &match);
  py::class_<PM::ICP>(m, "ICP")
      .def(py::init<>())
      .def("loadFromYaml",
           [](PM::ICP &icp, const std::string &filename) {
             std::ifstream ifs(filename);
             if (!ifs.is_open())
             {
               std::cout << "Failed to load " << filename << ". Use default configuration." << std::endl;
               icp.setDefault();
             }
             else
               icp.loadFromYaml(ifs);
           })
      .def("compute",
           [](PM::ICP &icp, const Matrix &source, const Matrix &target, const Matrix &guess) {
             DPPtr pc_source = fromEigen(source);
             DPPtr pc_target = fromEigen(target);
             Matrix T = guess;
             try
             {
               T = icp(*pc_source, *pc_target, guess);
             }
             catch (PM::ConvergenceError &e)
             {
               return std::make_pair(e.what(), T);
             }
             return std::make_pair("success", T);
           })
      // Same as compute, plus per-point class probabilities (N x C, background
      // first). Every correspondence is weighted by the probability that its two
      // points share a class (ClassAgreementOutlierFilter), on top of the
      // configured outlier filters.
      .def("compute_weighted",
           [](PM::ICP &icp, const Matrix &source, const Matrix &target, const Matrix &guess,
              const Matrix &source_prob, const Matrix &target_prob) {
             if (source_prob.cols() != target_prob.cols())
               throw std::invalid_argument("source and target class probabilities differ in class count");
             DPPtr pc_source = fromEigenClassProb(source, source_prob);
             DPPtr pc_target = fromEigenClassProb(target, target_prob);
             Matrix T = guess;
             std::string message = "success";
             {
               ScopedOutlierFilter scoped(icp, std::make_shared<ClassAgreementOutlierFilter>());
               try
               {
                 T = icp(*pc_source, *pc_target, guess);
               }
               catch (PM::ConvergenceError &e)
               {
                 message = e.what();
               }
             }
             return std::make_pair(message, T);
           })
      .def("getCovariance", [](const PM::ICP &icp) { return icp.errorMinimizer->getCovariance(); });
}
