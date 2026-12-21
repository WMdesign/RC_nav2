#include "robocon_planner/yastar.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <utility>
#include <vector>

////////////////////////////// Mask ///////////////////////////////

Mask::Mask() {
    mask = Mask::MaskMap();
    layerNames.clear();
    layerTimes.clear();
}

void Mask::setShape(int width, int height, int num_layers) {
    mask.shape = {height, width, num_layers};
    mask.data.assign(static_cast<size_t>(std::max(0, height)) *
                         static_cast<size_t>(std::max(0, width)) *
                         static_cast<size_t>(std::max(1, num_layers)),
                     0);
    reset();
    for (auto& t : layerTimes) {
        t = std::chrono::steady_clock::now();
    }
}

void Mask::reset() {
    std::fill(mask.data.begin(), mask.data.end(), 0);
    layerNames.clear();
    layerTimes.clear();
}

void Mask::reset(const std::string& maskName) {
    int targetLayer = -1;
    for (size_t a = 0; a < size(); a++) {
        if (layerNames[a] == maskName) {
            targetLayer = static_cast<int>(a);
            break;
        }
    }
    if (targetLayer == -1) {
        return;
    }
    const size_t layerId = static_cast<size_t>(targetLayer / 64);
    const int bitId = targetLayer % 64;
    const unsigned long long int bitChooser = ~(static_cast<unsigned long long int>(1) << bitId);
    const size_t stride = static_cast<size_t>(mask.shape[2]);
    for (size_t offset = layerId; offset < mask.data.size(); offset += stride) {
        mask.data[offset] &= bitChooser;
    }
    layerTimes[static_cast<size_t>(targetLayer)] = std::chrono::steady_clock::now();
}

size_t Mask::size() const {
    return layerNames.size();
}

bool Mask::masked(int x, int y) const {
    if (mask.shape.size() < 3 || mask.data.empty()) {
        return false;
    }
    const size_t base =
        (static_cast<size_t>(y) * static_cast<size_t>(mask.shape[1]) + static_cast<size_t>(x)) *
        static_cast<size_t>(mask.shape[2]);
    bool op = false;
    for (int a = 0; a < mask.shape[2]; a++) {
        op |= (mask.data[base + static_cast<size_t>(a)] != 0ULL);
    }
    return op;
}

bool Mask::pushMask(const TMatrix<u_char>& maskMap, const std::string& name, u_char maskValue) {
    if (mask.shape.size() < 3 || mask.shape[0] != maskMap.rows() || mask.shape[1] != maskMap.cols()) {
        std::cout << "\033[33mmask map shape error: shape[" << maskMap.rows() << ", " << maskMap.cols()
                  << "] should match map shape:[" << (mask.shape.size() > 0 ? mask.shape[0] : 0) << ", "
                  << (mask.shape.size() > 1 ? mask.shape[1] : 0) << "] skipped\033[0m" << std::endl;
        return false;
    }
    int curlayer = -1;
    for (size_t a = 0; a < size(); a++) {
        if (layerNames[a] == name) {
            curlayer = static_cast<int>(a);
            break;
        }
    }
    if (curlayer == -1) {
        size_t laSize = sizeof(unsigned long long int) * 8ULL * static_cast<size_t>(mask.shape[2]);
        if (size() >= laSize) {
            if (this->autoExtend) {
                const size_t cells = static_cast<size_t>(mask.shape[0]) * static_cast<size_t>(mask.shape[1]);
                const size_t old_layers = static_cast<size_t>(mask.shape[2]);
                const size_t new_layers = old_layers + 1;
                std::vector<unsigned long long int> extended(cells * new_layers, 0ULL);
                for (size_t a = 0; a < cells; a++) {
                    const size_t src = a * old_layers;
                    const size_t dst = a * new_layers;
                    std::copy(
                        mask.data.begin() + static_cast<std::ptrdiff_t>(src),
                        mask.data.begin() + static_cast<std::ptrdiff_t>(src + old_layers),
                        extended.begin() + static_cast<std::ptrdiff_t>(dst));
                }
                std::swap(mask.data, extended);
                mask.shape[2]++;
            } else {
                std::cout << "警告：当前仅支持" << laSize << "个以内的掩码，请预分配更多的层数！跳过" << std::endl;
                return false;
            }
        }
        curlayer = static_cast<int>(size());
        layerNames.push_back(name);
        layerTimes.push_back(std::chrono::steady_clock::now());
    }
    const size_t layerId = static_cast<size_t>(curlayer / 64);
    const int bitId = curlayer % 64;
    const unsigned long long int bitChooser = static_cast<unsigned long long int>(1) << bitId;
    const size_t num_layers = static_cast<size_t>(mask.shape[2]);
    for (Eigen::Index source = 0; source < maskMap.size(); source++) {
        const auto& src = maskMap.data()[source];
        auto& tgt = mask.data[static_cast<size_t>(source) * num_layers + layerId];
        if (src == maskValue) {
            tgt |= bitChooser;
        } else {
            tgt &= ~bitChooser;
        }
    }
    layerTimes[static_cast<size_t>(curlayer)] = std::chrono::steady_clock::now();
    return true;
}

double Mask::duration(const std::string& maskName) const {
    int targetLayer = -1;
    for (size_t a = 0; a < size(); a++) {
        if (layerNames[a] == maskName) {
            targetLayer = static_cast<int>(a);
            break;
        }
    }
    if (targetLayer == -1) {
        return 0.0;
    }
    const auto now = std::chrono::steady_clock::now();
    return std::chrono::duration<double>(now - layerTimes[static_cast<size_t>(targetLayer)]).count();
}

///////////////////////////////// utils ///////////////////////////////

inline float distanceFromLine(float l0x, float l0y, float l1x, float l1y, float x, float y) {
    const float dx = l1x - l0x;
    const float dy = l1y - l0y;
    const float dx2 = x - l0x;
    const float dy2 = y - l0y;
    const float dot = dx * dx2 + dy * dy2;
    const float d1 = dot / std::sqrt(dx * dx + dy * dy + 0.0001f);
    const float d12 = d1 * d1;
    return std::sqrt(std::max(0.0f, dx2 * dx2 + dy2 * dy2 - d12));
}

bool YAstar::lineInObsticle(const Eigen::Vector2f& start, const Eigen::Vector2f& end) {
    std::lock_guard<std::mutex> locker(mapLocker);
    if (occMap.rows() <= 0 || occMap.cols() <= 0 || mapping <= 0.0f) {
        return true;
    }
    int x0 = static_cast<int>(std::floor((start.x() - originPos.x()) / mapping));
    int y0 = static_cast<int>(std::floor((start.y() - originPos.y()) / mapping));
    const int x1 = static_cast<int>(std::floor((end.x() - originPos.x()) / mapping));
    const int y1 = static_cast<int>(std::floor((end.y() - originPos.y()) / mapping));

    if (x0 < 0 || x1 < 0 || y0 < 0 || y1 < 0 ||
        x0 >= occMap.cols() || x1 >= occMap.cols() || y0 >= occMap.rows() || y1 >= occMap.rows()) {
        return true;
    }

    const int dx = std::abs(x1 - x0);
    const int dy = std::abs(y1 - y0);
    const int sx = (x0 < x1) ? 1 : -1;
    const int sy = (y0 < y1) ? 1 : -1;
    int err = dx - dy;

    while (true) {
        if (isInObstacle(x0, y0)) {
            return true;
        }
        if (x0 == x1 && y0 == y1) {
            break;
        }

        const int e2 = 2 * err;
        if (e2 > -dy) {
            err -= dy;
            x0 += sx;
        }
        if (e2 < dx) {
            err += dx;
            y0 += sy;
        }
    }
    return false;
}

bool YAstar::pointInObsticle(float x, float y) {
    std::lock_guard<std::mutex> locker(mapLocker);
    if (occMap.rows() <= 0 || occMap.cols() <= 0 || mapping <= 0.0f) {
        return true;
    }
    const int x0 = static_cast<int>(std::floor((x - originPos.x()) / mapping));
    const int y0 = static_cast<int>(std::floor((y - originPos.y()) / mapping));
    if (x0 < 0 || y0 < 0 || x0 >= occMap.cols() || y0 >= occMap.rows()) {
        return true;
    }
    return isInObstacle(x0, y0);
}

bool YAstar::lineExceedsCostUnlocked(const Eigen::Vector2f& p1, const Eigen::Vector2f& p2, float max_cost) const {
    if (occMap.rows() <= 0 || occMap.cols() <= 0 || mapping <= 0.0f) {
        return true;
    }
    if (costMap.rows() != occMap.rows() || costMap.cols() != occMap.cols()) {
        return true;
    }

    const float dist = (p2 - p1).norm();
    const int steps = std::max(1, static_cast<int>(std::ceil(dist / (0.5f * mapping))));

    int prev_gx = 0;
    int prev_gy = 0;
    for (int s = 0; s <= steps; ++s) {
        const float t = static_cast<float>(s) / static_cast<float>(steps);
        const Eigen::Vector2f pt = p1 + t * (p2 - p1);
        const int gx = static_cast<int>(std::floor((pt.x() - originPos.x()) / mapping));
        const int gy = static_cast<int>(std::floor((pt.y() - originPos.y()) / mapping));

        if (gx < 0 || gx >= occMap.cols() || gy < 0 || gy >= occMap.rows()) {
            return true;
        }
        const float c = costMap(gy, gx);
        if (isInObstacle(gx, gy) || std::isinf(c) || c > max_cost) {
            return true;
        }

        if (s > 0 && gx != prev_gx && gy != prev_gy) {
            const float c1 = costMap(gy, prev_gx);
            if (isInObstacle(prev_gx, gy) || std::isinf(c1) || c1 > max_cost) {
                return true;
            }
            const float c2 = costMap(prev_gy, gx);
            if (isInObstacle(gx, prev_gy) || std::isinf(c2) || c2 > max_cost) {
                return true;
            }
        }
        prev_gx = gx;
        prev_gy = gy;
    }
    return false;
}

bool YAstar::lineExceedsCost(const Eigen::Vector2f& p1, const Eigen::Vector2f& p2, float max_cost) {
    std::lock_guard<std::mutex> locker(mapLocker);
    return lineExceedsCostUnlocked(p1, p2, max_cost);
}

std::vector<Eigen::Vector2f> YAstar::simplifyPathCostAware(const std::vector<Eigen::Vector2f>& path, float max_cost) {
    if (path.size() < 3) {
        return path;
    }

    std::lock_guard<std::mutex> locker(mapLocker);
    std::vector<Eigen::Vector2f> op;
    op.reserve(path.size());
    op.push_back(path.front());

    size_t current_index = 0;
    size_t next_index = 2;
    while (current_index < path.size() - 1) {
        if (next_index >= path.size()) {
            op.push_back(path.back());
            break;
        }
        if (!lineExceedsCostUnlocked(path[current_index], path[next_index], max_cost)) {
            ++next_index;
        } else {
            op.push_back(path[next_index - 1]);
            current_index = next_index - 1;
            next_index = current_index + 2;
        }
    }
    return op;
}

std::vector<Eigen::Vector2f> YAstar::simplifyPathDP(std::vector<Eigen::Vector2f>& path, int index0, int index1, float& threshold) {
    if (index1 - index0 <= 0) {
        return {path[static_cast<size_t>(index0)]};
    }
    if (index1 - index0 == 1) {
        return {path[static_cast<size_t>(index0)], path[static_cast<size_t>(index1)]};
    }

    const bool isInObs = lineInObsticle(path[static_cast<size_t>(index0)], path[static_cast<size_t>(index1)]);

    std::vector<float> distances(static_cast<size_t>(index1 - index0 - 1));
    std::transform(
        path.begin() + index0 + 1, path.begin() + index1, distances.begin(),
        [&](const auto& p) {
            return distanceFromLine(
                path[static_cast<size_t>(index0)].x(), path[static_cast<size_t>(index0)].y(),
                path[static_cast<size_t>(index1)].x(), path[static_cast<size_t>(index1)].y(),
                p.x(), p.y());
        });
    const int maxIndex =
        static_cast<int>(std::distance(distances.begin(), std::max_element(distances.begin(), distances.end()))) +
        index0 + 1;
    const float maxDistance = distances[static_cast<size_t>(maxIndex - index0 - 1)];

    if (maxDistance > threshold || isInObs) {
        auto path0 = this->simplifyPathDP(path, index0, maxIndex, threshold);
        auto path1 = this->simplifyPathDP(path, maxIndex, index1, threshold);
        if (path1.size() == 1) {
            path0.push_back(path1.back());
        } else {
            path0.insert(path0.end(), path1.begin() + 1, path1.end());
        }
        return path0;
    }
    return {path[static_cast<size_t>(index0)], path[static_cast<size_t>(index1)]};
}

std::vector<Eigen::Vector2f> YAstar::simplifyPath(std::vector<Eigen::Vector2f>& path, float threshold) {
    if (path.size() < 2) {
        return path;
    }
    const int index0 = 0;
    const int index1 = static_cast<int>(path.size()) - 1;
    return this->simplifyPathDP(path, index0, index1, threshold);
}

std::vector<Eigen::Vector2f> YAstar::simplifyPathHypot(const std::vector<Eigen::Vector2f>& original_path) {
    if (original_path.size() < 3) {
        return original_path;
    }

    std::vector<Eigen::Vector2f> op;
    op.push_back(original_path[0]);

    size_t current_index = 0;
    size_t next_index = 2;
    while (current_index < original_path.size() - 1) {
        if (next_index >= original_path.size()) {
            op.push_back(original_path.back());
            break;
        }

        const auto& start = original_path[current_index];
        const auto& end = original_path[next_index];

        if (!lineInObsticle(start, end)) {
            next_index++;
        } else {
            op.push_back(original_path[next_index - 1]);
            current_index = next_index - 1;
            next_index = current_index + 2;
        }
    }
    return op;
}

std::vector<Eigen::Vector2i> YAstar::densifyPath(std::vector<Eigen::Vector2f>& _path) {
    std::vector<Eigen::Vector2i> path;
    if (_path.empty() || mapping <= 0.0f) {
        return path;
    }
    for (size_t a = 0; a + 1 < _path.size(); a++) {
        int x0 = static_cast<int>(std::floor((_path[a].x() - originPos.x()) / mapping));
        int y0 = static_cast<int>(std::floor((_path[a].y() - originPos.y()) / mapping));
        const int x1 = static_cast<int>(std::floor((_path[a + 1].x() - originPos.x()) / mapping));
        const int y1 = static_cast<int>(std::floor((_path[a + 1].y() - originPos.y()) / mapping));
        const int dx = std::abs(x1 - x0);
        const int dy = std::abs(y1 - y0);
        const int sx = (x0 < x1) ? 1 : -1;
        const int sy = (y0 < y1) ? 1 : -1;
        int err = dx - dy;
        while (true) {
            if (x0 == x1 && y0 == y1) {
                break;
            }
            path.emplace_back(x0, y0);
            const int e2 = 2 * err;
            if (e2 > -dy) {
                err -= dy;
                x0 += sx;
            }
            if (e2 < dx) {
                err += dx;
                y0 += sy;
            }
        }
    }
    path.emplace_back(
        static_cast<int>(std::floor((_path.back().x() - originPos.x()) / mapping)),
        static_cast<int>(std::floor((_path.back().y() - originPos.y()) / mapping)));
    return path;
}

float YAstar::getLength(const std::vector<Eigen::Vector2f>& _path) {
    if (_path.size() < 2) {
        return 0.0f;
    }
    double reducer = 0.0;
    for (size_t a = 0; a + 1 < _path.size(); a++) {
        reducer += static_cast<double>((_path[a] - _path[a + 1]).norm());
    }
    return static_cast<float>(reducer);
}

////////////////////////////// Tools //////////////////////////////

std::vector<Eigen::Vector2f> YAstar::Tools::simplifyPathDP(std::vector<Eigen::Vector2f>& path, int index0, int index1, float& threshold) {
    if (index1 - index0 <= 2) {
        return {path[static_cast<size_t>(index0)]};
    }
    std::vector<float> distances(static_cast<size_t>(index1 - index0 - 1));
    std::transform(
        path.begin() + index0 + 1, path.begin() + index1, distances.begin(),
        [&](const auto& p) {
            return distanceFromLine(
                path[static_cast<size_t>(index0)].x(), path[static_cast<size_t>(index0)].y(),
                path[static_cast<size_t>(index1)].x(), path[static_cast<size_t>(index1)].y(),
                p.x(), p.y());
        });
    const int maxIndex =
        static_cast<int>(std::distance(distances.begin(), std::max_element(distances.begin(), distances.end()))) +
        index0 + 1;
    const float maxDistance = distances[static_cast<size_t>(maxIndex - index0 - 1)];
    if (maxDistance > threshold) {
        auto path0 = Tools::simplifyPathDP(path, index0, maxIndex, threshold);
        auto path1 = Tools::simplifyPathDP(path, maxIndex, index1, threshold);
        path0.insert(path0.end(), path1.begin(), path1.end());
        return path0;
    }
    return {path[static_cast<size_t>(index1)]};
}

std::vector<Eigen::Vector2f> YAstar::Tools::simplifyPath(std::vector<Eigen::Vector2f>& path, float threshold) {
    if (path.size() < 2) {
        return path;
    }
    const int index0 = 0;
    const int index1 = static_cast<int>(path.size()) - 1;
    auto noStart = Tools::simplifyPathDP(path, index0, index1, threshold);
    noStart.insert(noStart.begin(), path.front());
    return noStart;
}

////////////////////////////// AStar //////////////////////////////

YAstar::YAstar() {
    reseted = false;
    resetedCostMap = false;
    externalCostMap_ = false;
    setMapping(1.f);
    setOriginPos(0.f, 0.f);
    nodeMap = TMatrix<Node>::Zero(0, 0);
    costMap = TMatrix<float>::Zero(0, 0);
    occMap = TMatrix<float>::Zero(0, 0);
    mask.setShape(0, 0);
    reset();
    costWeight = 1.0f;
    setCostField(1.f, [](float x) { return 1.f / x; });
}

YAstar::YAstar(int width, int height, float _mapping, float originx, float originy) : YAstar() {
    reseted = false;
    resetedCostMap = false;
    externalCostMap_ = false;
    setMapping(_mapping);
    setOriginPos(originx, originy);
    nodeMap = TMatrix<Node>::Zero(height, width);
    costMap = TMatrix<float>::Zero(height, width);
    occMap = TMatrix<float>::Zero(height, width);
    mask.setShape(width, height);
    reset();
}

void YAstar::setMapping(float _mapping) {
    mapping = _mapping;
}

void YAstar::setOriginPos(float x, float y) {
    originPos = Eigen::Vector2f(x, y);
}

void YAstar::setOriginPos(Eigen::Vector2f _originPos) {
    originPos = std::move(_originPos);
}

void YAstar::setOccThs(float ths) {
    occThs = ths;
}

void YAstar::setCostWeight(float weight) {
    costWeight = weight;
}

void YAstar::setMap(int width, int height, u_char* mapData) {
    {
        std::lock_guard<std::mutex> locker(mapLocker);
        nodeMap = TMatrix<Node>::Zero(height, width);
        costMap = TMatrix<float>::Zero(height, width);
        occMap = TMatrix<float>::Zero(height, width);
        mask.setShape(width, height);
        std::transform(mapData, mapData + width * height, occMap.data(), [](const auto& x) {
            return x == 0 ? 1.f : 0.f;
        });
        externalCostMap_ = false;
        resetedCostMap = false;
    }
    reset();
}

void YAstar::setMap(int width, int height, float mapping, float originx, float originy, std::vector<int8_t>& data) {
    {
        std::lock_guard<std::mutex> locker(mapLocker);
        nodeMap = TMatrix<Node>::Zero(height, width);
        costMap = TMatrix<float>::Zero(height, width);
        occMap = TMatrix<float>::Zero(height, width);
        mask.setShape(width, height);
        std::transform(data.begin(), data.end(), occMap.data(), [](int8_t x) {
            return (x == 0) ? 0.f : 1.f;
        });
        this->mapping = mapping;
        setOriginPos(originx, originy);
        externalCostMap_ = false;
        resetedCostMap = false;
    }
    reset();
}

void YAstar::setCostMap(
    int width, int height, float mapping, float originx, float originy,
    const uint8_t* data,
    float squeeze_penalty_max,
    float restricted_penalty_max,
    float unknown_cost) {
    if (width <= 0 || height <= 0 || mapping <= 0.0f || data == nullptr) {
        return;
    }

    std::lock_guard<std::mutex> locker(mapLocker);
    this->mapping = mapping;
    originPos = Eigen::Vector2f(originx, originy);

    if (occMap.rows() != height || occMap.cols() != width ||
        costMap.rows() != height || costMap.cols() != width ||
        nodeMap.rows() != height || nodeMap.cols() != width) {
        nodeMap = TMatrix<Node>::Zero(height, width);
        costMap = TMatrix<float>::Zero(height, width);
        occMap = TMatrix<float>::Zero(height, width);
        mask.setShape(width, height);
    }

    const size_t total = static_cast<size_t>(width) * static_cast<size_t>(height);
    float* cost_ptr = costMap.data();
    float* occ_ptr = occMap.data();
    constexpr float INF = std::numeric_limits<float>::infinity();
    const float safe_unknown_cost = std::max(1.0f, unknown_cost);

    for (size_t i = 0; i < total; ++i) {
        const uint8_t c = data[i];
        if (c == 255) {
            cost_ptr[i] = safe_unknown_cost;
            occ_ptr[i] = 0.0f;
        } else if (c >= 253) {
            cost_ptr[i] = INF;
            occ_ptr[i] = 1.0f;
        } else if (c >= 128) {
            const float t = static_cast<float>(c - 128) / 124.0f;
            cost_ptr[i] = 1.0f + squeeze_penalty_max + t * (restricted_penalty_max - squeeze_penalty_max);
            occ_ptr[i] = 0.0f;
        } else if (c >= 1) {
            const float t = static_cast<float>(c) / 127.0f;
            cost_ptr[i] = 1.0f + t * squeeze_penalty_max;
            occ_ptr[i] = 0.0f;
        } else {
            cost_ptr[i] = 1.0f;
            occ_ptr[i] = 0.0f;
        }
    }

    externalCostMap_ = true;
    resetedCostMap = true;
    reseted = false;
}

void YAstar::setMaskNumLayers(int numLayers) {
    mask.setShape(static_cast<int>(occMap.cols()), static_cast<int>(occMap.rows()), numLayers);
}

void YAstar::setMaskMap(const YAstar::TMatrix<u_char>& maskMap, const std::string& name, u_char maskValue) {
    if (maskMap.rows() != occMap.rows() || maskMap.cols() != occMap.cols()) {
        std::cout << "\033[33mmask map shape error: shape[" << maskMap.rows() << ", " << maskMap.cols()
                  << "] should match map shape:[" << occMap.rows() << ", " << occMap.cols() << "] skipped\033[0m"
                  << std::endl;
        return;
    }
    mask.pushMask(maskMap, name, maskValue);
}

void YAstar::setMaskMapTimed(const YAstar::TMatrix<u_char>& maskMap, const std::string& name, double duration, int maxCount, u_char maskValue) {
    const std::string basename = name + "@";
    std::vector<int> ids, indexs, freeIds, freeIndexs;
    std::vector<double> durations;
    for (size_t i = 0; i < mask.size(); i++) {
        if (mask.layerNames[i].find(basename) == 0) {
            const std::string substr = mask.layerNames[i].substr(basename.size());
            const int id = std::stoi(substr);
            const double dur = mask.duration(mask.layerNames[i]);
            std::string& layerName = mask.layerNames[i];
            if (id >= 0) {
                if (dur > duration) {
                    mask.reset(layerName);
                    mask.layerNames[i] = basename + std::to_string(-1 * static_cast<int>(freeIds.size()));
                    freeIds.push_back(id);
                    freeIndexs.push_back(static_cast<int>(i));
                } else {
                    ids.push_back(id);
                    indexs.push_back(static_cast<int>(i));
                    durations.push_back(dur);
                }
            } else {
                freeIds.push_back(id);
                freeIndexs.push_back(static_cast<int>(i));
            }
        }
    }
    if (freeIds.empty()) {
        if (static_cast<int>(indexs.size()) < maxCount && mask.size() < sizeof(unsigned long long int) * 8) {
            const std::string newname = basename + std::to_string(ids.size());
            mask.pushMask(maskMap, newname, maskValue);
        } else if (!durations.empty()) {
            const auto maxele = std::max_element(durations.begin(), durations.end()) - durations.begin();
            const int maxIndex = indexs[static_cast<size_t>(maxele)];
            const std::string oldname = mask.layerNames[static_cast<size_t>(maxIndex)];
            mask.pushMask(maskMap, oldname, maskValue);
        }
    } else {
        for (size_t a = 0; a < indexs.size(); a++) {
            mask.layerNames[static_cast<size_t>(indexs[a])] = basename + std::to_string(a);
        }
        const int index = freeIndexs.back();
        const std::string newname = basename + std::to_string(indexs.size());
        mask.layerNames[static_cast<size_t>(index)] = newname;
        mask.pushMask(maskMap, newname, maskValue);
    }
}

#if defined(YASTAR_USE_OPENCV) && defined(OPENCV_ALL_HPP)
bool YAstar::setMaskPoly(std::vector<Eigen::Vector2f>& poly, const std::string& name) {
    auto polyInt = transformPos(poly);
    YAstar::TMatrix<u_char> maskMap = YAstar::TMatrix<u_char>::Constant(occMap.rows(), occMap.cols(), 255);
    Tools::fillPoly(maskMap, polyInt, static_cast<u_char>(0));
    return mask.pushMask(maskMap, name, 0);
}
#endif

Eigen::Vector2f YAstar::getOriginPos() const {
    return originPos;
}

float YAstar::getMapping() const {
    return mapping;
}

int YAstar::getMapShape(int atDim) const {
    return static_cast<int>(atDim == 0 ? occMap.rows() : occMap.cols());
}

double YAstar::getMaskDuration(const std::string& maskName) const {
    return mask.duration(maskName);
}

YAstar::TMatrix<float> YAstar::getCostMap() const {
    std::lock_guard<std::mutex> locker(mapLocker);
    return costMap;
}

YAstar::TMatrix<u_char> YAstar::getCostMapImage() {
    std::lock_guard<std::mutex> locker(mapLocker);
    Eigen::Matrix<u_char, Eigen::Dynamic, Eigen::Dynamic, Eigen::RowMajor> costMapImage(costMap.rows(), costMap.cols());
    for (int i = 0; i < costMap.rows(); i++) {
        for (int j = 0; j < costMap.cols(); j++) {
            float scale = costMap(i, j);
            scale = std::min(std::max(scale, 0.f), 255.f);
            costMapImage(i, j) = static_cast<u_char>(scale);
        }
    }
    return costMapImage;
}

YAstar::TMatrix<float> YAstar::getSDF() {
#if defined(YASTAR_USE_OPENCV) && defined(OPENCV_ALL_HPP)
    {
        TMatrix<float> op(occMap.rows(), occMap.cols());
        cv::Mat dst(static_cast<int>(occMap.rows()), static_cast<int>(occMap.cols()), CV_32FC1, op.data());
        auto src0 = getMap();
        cv::Mat src(static_cast<int>(occMap.rows()), static_cast<int>(occMap.cols()), CV_8UC1, src0.data());
        cv::distanceTransform(src, dst, cv::DIST_L2, cv::DIST_MASK_PRECISE, CV_32F);
        dst = dst * mapping;
        return op;
    }
#else
    const int width = static_cast<int>(occMap.cols());
    const int height = static_cast<int>(occMap.rows());
    if (width <= 0 || height <= 0) {
        return YAstar::TMatrix<float>();
    }
    YAstar::TMatrix<float> sdfMap(height, width);

    auto dt_1d_felzenszwalb = [](const std::vector<float>& f, std::vector<float>& dt, std::vector<int>& v, std::vector<float>& z) {
        const int n = static_cast<int>(f.size());
        if (n == 0) {
            return;
        }

        constexpr float INF = std::numeric_limits<float>::infinity();
        int first_finite_q = -1;
        for (int i = 0; i < n; ++i) {
            if (!std::isinf(f[static_cast<size_t>(i)])) {
                first_finite_q = i;
                break;
            }
        }

        if (first_finite_q == -1) {
            std::fill(dt.begin(), dt.end(), INF);
            return;
        }

        v[0] = first_finite_q;
        z[0] = -INF;
        z[1] = +INF;
        int k = 0;

        for (int q = first_finite_q + 1; q < n; ++q) {
            const float f_q = f[static_cast<size_t>(q)];
            if (std::isinf(f_q)) {
                continue;
            }

            while (true) {
                const int s = v[static_cast<size_t>(k)];
                const float f_s = f[static_cast<size_t>(s)];
                const float intersect =
                    (f_q + static_cast<float>(q * q) - f_s - static_cast<float>(s * s)) /
                    (2.0f * static_cast<float>(q - s));

                if (k >= 0 && intersect <= z[static_cast<size_t>(k)]) {
                    if (k == 0) {
                        v[0] = q;
                        z[0] = -INF;
                        z[1] = +INF;
                        k = 0;
                        break;
                    }
                    k--;
                } else {
                    k++;
                    v[static_cast<size_t>(k)] = q;
                    z[static_cast<size_t>(k)] = intersect;
                    z[static_cast<size_t>(k + 1)] = +INF;
                    break;
                }
            }
        }

        k = 0;
        for (int q = 0; q < n; ++q) {
            while (z[static_cast<size_t>(k + 1)] < static_cast<float>(q)) {
                k++;
            }
            const int s = v[static_cast<size_t>(k)];
            const float dx = static_cast<float>(q - s);
            if (std::isinf(f[static_cast<size_t>(s)])) {
                dt[static_cast<size_t>(q)] = INF;
            } else {
                dt[static_cast<size_t>(q)] = dx * dx + f[static_cast<size_t>(s)];
            }
        }
    };

    constexpr float INF = std::numeric_limits<float>::infinity();
    for (int y = 0; y < height; ++y) {
        for (int x = 0; x < width; ++x) {
            sdfMap(y, x) = isInObstacle(x, y) ? 0.0f : INF;
        }
    }

    std::vector<float> col_f(static_cast<size_t>(height));
    std::vector<float> col_dt(static_cast<size_t>(height));
    std::vector<int> col_v(static_cast<size_t>(height));
    std::vector<float> col_z(static_cast<size_t>(height + 1));

    for (int x = 0; x < width; ++x) {
        for (int y = 0; y < height; ++y) {
            col_f[static_cast<size_t>(y)] = sdfMap(y, x);
        }
        dt_1d_felzenszwalb(col_f, col_dt, col_v, col_z);
        for (int y = 0; y < height; ++y) {
            sdfMap(y, x) = col_dt[static_cast<size_t>(y)];
        }
    }

    std::vector<float> row_f(static_cast<size_t>(width));
    std::vector<float> row_dt(static_cast<size_t>(width));
    std::vector<int> row_v(static_cast<size_t>(width));
    std::vector<float> row_z(static_cast<size_t>(width + 1));

    for (int y = 0; y < height; ++y) {
        for (int x = 0; x < width; ++x) {
            row_f[static_cast<size_t>(x)] = sdfMap(y, x);
        }
        dt_1d_felzenszwalb(row_f, row_dt, row_v, row_z);
        for (int x = 0; x < width; ++x) {
            sdfMap(y, x) = row_dt[static_cast<size_t>(x)];
        }
    }

    for (int y = 0; y < height; ++y) {
        for (int x = 0; x < width; ++x) {
            const float val_sq = sdfMap(y, x);
            if (!std::isinf(val_sq) && val_sq >= 0.0f) {
                sdfMap(y, x) = std::sqrt(val_sq) * mapping;
            } else {
                sdfMap(y, x) = INF;
            }
        }
    }

    return sdfMap;
#endif
}

YAstar::TMatrix<u_char> YAstar::getMap() {
    std::lock_guard<std::mutex> locker(mapLocker);
    Eigen::Matrix<u_char, Eigen::Dynamic, Eigen::Dynamic, Eigen::RowMajor> op(this->occMap.rows(), this->occMap.cols());
    for (int i = 0; i < this->occMap.rows(); i++) {
        for (int j = 0; j < this->occMap.cols(); j++) {
            op(i, j) = static_cast<u_char>(isInObstacle(j, i) ? 0 : 255);
        }
    }
    return op;
}

void YAstar::initCostMap(bool sparse) {
    resetedCostMap = true;
    if (sparse) {
        auto sdf = getSDF();
        std::lock_guard<std::mutex> locker(mapLocker);
        for (int i = 0; i < sdf.rows(); i++) {
            for (int j = 0; j < sdf.cols(); j++) {
                const float dist = sdf(i, j);
                if (dist < 0.00001f) {
                    costMap(i, j) = std::numeric_limits<float>::infinity();
                } else {
                    costMap(i, j) = decayFunction(dist) + 1.f;
                }
            }
        }
    } else {
        std::lock_guard<std::mutex> locker(mapLocker);
        for (int i = 0; i < occMap.rows(); i++) {
            for (int j = 0; j < occMap.cols(); j++) {
                if (isInObstacle(j, i)) {
                    costMap(i, j) = std::numeric_limits<float>::infinity();
                    continue;
                }
                const int x = j;
                const int y = i;
                float cost0 = 1.f;
                for (const auto& mask0 : biasMask) {
                    const int nx = mask0.first.first + x;
                    const int ny = mask0.first.second + y;
                    if (nx < 0 || nx >= occMap.cols() || ny < 0 || ny >= occMap.rows()) {
                        continue;
                    }
                    if (isInObstacle(nx, ny)) {
                        cost0 = mask0.second.second;
                        break;
                    }
                }
                costMap(i, j) = cost0;
            }
        }
    }
}

std::vector<Eigen::Vector2f> YAstar::search(Eigen::Vector2f start, Eigen::Vector2f end) {
    if (!externalCostMap_ && !resetedCostMap) {
        bool need_init = false;
        {
            std::lock_guard<std::mutex> locker(mapLocker);
            need_init = (occMap.rows() > 0 && occMap.cols() > 0 && mapping > 0.0f && !externalCostMap_ && !resetedCostMap);
        }
        if (need_init) {
            initCostMap();
        }
    }

    std::lock_guard<std::mutex> locker(mapLocker);
    if (occMap.rows() <= 0 || occMap.cols() <= 0 || mapping <= 0.0f) {
        std::cout << "\033[33mError: map is empty! return start point only\033[0m" << std::endl;
        return {start};
    }
    if (!reseted) {
        resetUnlocked();
    }
    reseted = false;
    if (!externalCostMap_) {
        resetedCostMap = false;
    }

    const int startx = static_cast<int>(std::floor((start.x() - originPos.x()) / mapping));
    const int starty = static_cast<int>(std::floor((start.y() - originPos.y()) / mapping));
    const int endx = static_cast<int>(std::floor((end.x() - originPos.x()) / mapping));
    const int endy = static_cast<int>(std::floor((end.y() - originPos.y()) / mapping));

    if (startx < 0 || startx >= occMap.cols() || starty < 0 || starty >= occMap.rows()) {
        std::cout << "\033[33mError: start point out of map! return start point only\033[0m" << std::endl;
        return {start};
    }
    if (endx < 0 || endx >= occMap.cols() || endy < 0 || endy >= occMap.rows()) {
        std::cout << "\033[33mError: end point out of map! return start point only\033[0m" << std::endl;
        return {start};
    }
    if (std::isinf(costMap(endy, endx)) || isInObstacle(endx, endy)) {
        std::cout << "\033[33mError: end point is in lethal obstacle! return start point only\033[0m" << std::endl;
        return {start};
    }

    std::priority_queue<OpenEntry, std::vector<OpenEntry>, std::greater<OpenEntry>> openList;
    const float start_h = std::hypotf(static_cast<float>(startx - endx), static_cast<float>(starty - endy));
    Node startNode(0.f, start_h, -1);
    nodeMap(starty, startx) = startNode;
    const size_t start_idx =
        static_cast<size_t>(starty) * static_cast<size_t>(nodeMap.cols()) + static_cast<size_t>(startx);
    openList.push(OpenEntry{start_h, 0.f, start_idx});

    const int cols = static_cast<int>(nodeMap.cols());
    const int rows = static_cast<int>(nodeMap.rows());

    while (!openList.empty()) {
        const OpenEntry top = openList.top();
        openList.pop();
        int index = static_cast<int>(top.index);
        int y = index / cols;
        int x = index % cols;

        if (nodeMap(y, x).closed || top.g > nodeMap(y, x).cost + 1e-5f) {
            continue;
        }

        if (x == endx && y == endy) {
            std::vector<Eigen::Vector2f> path;
            while (index != -1) {
                path.emplace_back(
                    (static_cast<float>(x) + 0.5f) * mapping + originPos.x(),
                    (static_cast<float>(y) + 0.5f) * mapping + originPos.y());
                index = nodeMap.data()[index].parent;
                if (index == -1) {
                    break;
                }
                x = index % cols;
                y = index / cols;
            }
            std::reverse(path.begin(), path.end());
            return path;
        }

        nodeMap(y, x).closed = true;

        constexpr int neighbour[8][2] = {{-1, 0}, {1, 0}, {0, -1}, {0, 1}, {-1, -1}, {-1, 1}, {1, -1}, {1, 1}};
        for (int i = 0; i < 8; i++) {
            const int nx = x + neighbour[i][1];
            const int ny = y + neighbour[i][0];
            if (nx >= 0 && nx < cols && ny >= 0 && ny < rows) {
                if (i >= 4 && (std::isinf(costMap(y, nx)) || std::isinf(costMap(ny, x)))) {
                    continue;
                }
                const size_t nindex = static_cast<size_t>(ny) * static_cast<size_t>(cols) + static_cast<size_t>(nx);
                if (costMap.data()[nindex] < std::numeric_limits<float>::infinity() && !mask.masked(nx, ny)) {
                    auto& nd = nodeMap(ny, nx);
                    if (nd.closed) {
                        continue;
                    }
                    const float step_scale = (i < 4) ? 1.0f : 1.41421356f;
                    const float newCost = nodeMap(y, x).cost + costMap(ny, nx) * costWeight * step_scale;
                    if (newCost < nd.cost) {
                        nd.cost = newCost;
                        const auto delx = static_cast<float>(nx - endx);
                        const auto dely = static_cast<float>(ny - endy);
                        nd.estim = std::hypotf(delx, dely);
                        nd.parent = index;
                        openList.push(OpenEntry{nd.cost + nd.estim, newCost, nindex});
                    }
                }
            }
        }
    }

    std::cout << "\033[31mError: No path found! return start point only\033[0m" << std::endl;
    return {start};
}

Eigen::Vector2i YAstar::transformPos(const Eigen::Vector2f& pos) const {
    return {
        static_cast<int>(std::floor((pos.x() - originPos.x()) / mapping)),
        static_cast<int>(std::floor((pos.y() - originPos.y()) / mapping))};
}

Eigen::Vector2f YAstar::transformPos(const Eigen::Vector2i& pos) const {
    return {
        (static_cast<float>(pos.x()) + 0.5f) * mapping + originPos.x(),
        (static_cast<float>(pos.y()) + 0.5f) * mapping + originPos.y()};
}

std::vector<Eigen::Vector2i> YAstar::transformPos(const std::vector<Eigen::Vector2f>& pos) const {
    std::vector<Eigen::Vector2i> ret(pos.size());
    for (size_t i = 0; i < pos.size(); i++) {
        ret[i] = transformPos(pos[i]);
    }
    return ret;
}

std::vector<Eigen::Vector2f> YAstar::transformPos(const std::vector<Eigen::Vector2i>& pos) const {
    std::vector<Eigen::Vector2f> ret(pos.size());
    for (size_t i = 0; i < pos.size(); i++) {
        ret[i] = transformPos(pos[i]);
    }
    return ret;
}

Eigen::Vector2f YAstar::findSavePoint(float xf, float yf, float maxRadius) {
    std::lock_guard<std::mutex> locker(mapLocker);
    if (occMap.rows() <= 0 || occMap.cols() <= 0 || mapping <= 0.0f) {
        return {xf, yf};
    }

    const int x = static_cast<int>(std::floor((xf - originPos.x()) / mapping));
    const int y = static_cast<int>(std::floor((yf - originPos.y()) / mapping));
    int maxRad = std::isnan(maxRadius)
                     ? static_cast<int>(std::max(occMap.rows(), occMap.cols()))
                     : static_cast<int>(std::ceil(maxRadius / mapping));
    maxRad = std::max(0, maxRad);

    const int cols = static_cast<int>(occMap.cols());
    const int rows = static_cast<int>(occMap.rows());

    for (int r = 0; r <= maxRad; r++) {
        bool found = false;
        int best_i = 0;
        int best_j = 0;
        int best_d2 = std::numeric_limits<int>::max();

        auto check_cell = [&](int i, int j) {
            if (i >= 0 && i < cols && j >= 0 && j < rows && !isInObstacle(i, j)) {
                const int dx = i - x;
                const int dy = j - y;
                const int d2 = dx * dx + dy * dy;
                if (d2 < best_d2) {
                    best_d2 = d2;
                    best_i = i;
                    best_j = j;
                    found = true;
                }
            }
        };

        if (r == 0) {
            check_cell(x, y);
        } else {
            for (int i = x - r; i <= x + r; i++) {
                check_cell(i, y - r);
                check_cell(i, y + r);
            }
            for (int j = y - r + 1; j <= y + r - 1; j++) {
                check_cell(x - r, j);
                check_cell(x + r, j);
            }
        }

        if (found) {
            return {
                (static_cast<float>(best_i) + 0.5f) * mapping + originPos.x(),
                (static_cast<float>(best_j) + 0.5f) * mapping + originPos.y()};
        }
    }
    return {xf, yf};
}

bool YAstar::isInObstacle(int x, int y) const {
    if (mask.masked(x, y) || occMap(y, x) > occThs) {
        return true;
    }
    if (costMap.rows() == occMap.rows() && costMap.cols() == occMap.cols() && std::isinf(costMap(y, x))) {
        return true;
    }
    return false;
}

bool YAstar::isInObstacle(int index) const {
    const int cols = static_cast<int>(occMap.cols());
    if (cols <= 0) {
        return true;
    }
    const int x = index % cols;
    const int y = index / cols;
    return isInObstacle(x, y);
}

void YAstar::resetUnlocked() {
    nodeMap = nodeMap.unaryExpr([](const Node&) {
        return Node::zero();
    });
    reseted = true;
}

void YAstar::reset() {
    std::lock_guard<std::mutex> locker(mapLocker);
    resetUnlocked();
}

void YAstar::resetMask() {
    mask.reset();
}

void YAstar::resetMask(const std::string& maskName) {
    mask.reset(maskName);
}
