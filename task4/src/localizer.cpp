#include "localizer.h"
#include <algorithm>
#include <cmath>

// la pose inicial se optine en a izq dentro del tercer paquete y ahí se tiene que obtener la pose inicial

Localizer::Localizer(const RoomLayout &room) : room_(room) {}

std::vector<Eigen::Vector2f> Localizer::to_world(const std::vector<Corner> &detected_robot, const Pose2D &pose) const
{
    // TODO (1): p_world = R(theta) * p_robot + t for every detected corner, in the same order (Eigen::Rotation2Df).

    return {};
}

std::vector<Localizer::Match> Localizer::associate(const std::vector<Corner> &detected_robot, const std::vector<Eigen::Vector2f> &world) const
{
    // TODO (2): list every (detected, nominal) pair with equal convexity and distance < GATE. Sort by distance and take
    //           pairs greedily, closest first, using each detected and each nominal corner at most once.
    return {};
}

Pose2D Localizer::fit_rigid(const std::vector<Match> &matches, const std::vector<Eigen::Vector2f> &world,
                            const Pose2D &pose) const
{
    // TODO (3): the rigid motion that best superimposes the matched world points d_i on their nominal corners n_i.
    //           Centroids cd, cn; dtheta = atan2( sum cross(d_i - cd, n_i - cn), sum dot(d_i - cd, n_i - cn) ).
    //           The correction maps a world point q to R(dtheta) (q - cd) + cn: apply it to the robot position, and
    //           add dtheta to the heading (wrap it with wrap_angle).
    return pose;
}

Pose2D Localizer::fit_translation(const std::vector<Match> &matches, const std::vector<Eigen::Vector2f> &world,
                                  const Pose2D &pose) const
{
    // TODO (4): with one match the rotation is unobservable. Shift the robot by n - d (nominal minus detected world
    //           point) and keep theta.
    return pose;
}

float Localizer::rms(const std::vector<Match> &matches, const std::vector<Eigen::Vector2f> &world) const
{
    // TODO (5): root mean square of |d_i - n_i| over the matches (mm).
    return 0.f;
}

// Stage 1: known correspondences. Pair the detected corners with the room corners once, at the predicted pose, and fit.
TrackResult Localizer::track(const std::vector<Corner> &detected_robot, const Pose2D &predicted)
{
    TrackResult result;
    result.pose = predicted;

    // TODO (5): to_world with the predicted pose, then associate once. No match: return the prediction unchanged.
    //           Fit with fit_translation (1 match) or fit_rigid (>= 2) and set result.pose and result.matched.
    //           result.rms: project the detected corners again with the new pose and call rms on the SAME matches
    //           (do not associate again).

    return result;
}

std::vector<Localizer::Hypothesis> Localizer::make_hypotheses(const std::vector<Corner> &detected_robot) const
{
    // TODO (6): one hypothesis for every pair (detected corner i, nominal corner j) of the same convexity.
    //           If they are the same physical corner, the bisectors fix the heading: bisector_j = R(theta) * bisector_i.
    //           Then the positions fix the translation: p_j = R(theta) * p_i + t.
    return {};
}

void Localizer::score_hypothesis(const std::vector<Corner> &detected_robot, Hypothesis &h) const
{
    // TODO (7): project the detected corners with h.pose, associate them, and set h.score (number of matches) and h.rms
    //           (0 when there are no matches).
    h.score = 0;
    h.rms = 0;
}

bool Localizer::better(const Hypothesis &a, const Hypothesis &b)
{
    // TODO (7): a is better than b with a higher score; on equal scores, with a lower rms.
    return false;
}

// Stage 2: pose without a prior.
std::optional<Pose2D> Localizer::globalize(const std::vector<Corner> &detected_robot)
{
    // TODO (8): with fewer than MIN_SCORE corners return nullopt. Otherwise: make_hypotheses, score each one,
    //           keep the best according to better(); if its score < MIN_SCORE return nullopt; else refine its pose
    //           with track() and return the refined pose.
    return std::nullopt;
}

// Given utility, already implemented: wraps an angle to (-pi, pi].
float Localizer::wrap_angle(float a)
{
    const float two_pi = 2.f * static_cast<float>(M_PI);
    a = std::fmod(a, two_pi);
    if (a > static_cast<float>(M_PI))
        a -= two_pi;
    if (a <= -static_cast<float>(M_PI))
        a += two_pi;
    return a;
}
