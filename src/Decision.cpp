#include "Decision.h"
#include "test.h"
#include <algorithm>
#include <iostream>
#include <cmath>
#include <limits>
//#include <matplotlibcpp.h>

using namespace std;

namespace {

double wrapped_angle_delta(double angle) {
    return std::atan2(std::sin(angle), std::cos(angle));
}

bool reverse_corridor_is_free(const Environmental_map& map,
                              int robot_x, int robot_y, double yaw_rad,
                              double resolution, double distance) {
    if (resolution <= 0.0 || distance <= 0.0 ||
        map.Read_state(robot_x, robot_y) == 3) {
        return false;
    }

    const int steps = static_cast<int>(std::ceil(distance / resolution));
    const int half_width_cells = static_cast<int>(
        std::ceil(ROBOT_ESCAPE_CORRIDOR_HALF_WIDTH_M / resolution));
    const double reverse_x = -std::cos(yaw_rad);
    const double reverse_y = -std::sin(yaw_rad);
    const double perpendicular_x = -reverse_y;
    const double perpendicular_y = reverse_x;

    for (int step = 1; step <= steps; ++step) {
        const double center_x = robot_x + reverse_x * step;
        const double center_y = robot_y + reverse_y * step;
        for (int lateral = -half_width_cells; lateral <= half_width_cells; ++lateral) {
            const int x = static_cast<int>(std::lround(
                center_x + perpendicular_x * lateral));
            const int y = static_cast<int>(std::lround(
                center_y + perpendicular_y * lateral));

            // Unknown, occupied, and out-of-map cells are all unsafe for reversing.
            if (map.Read_state(x, y) != 2) {
                return false;
            }
        }
    }
    return true;
}

}  // namespace

Decision_tree::Decision_tree(void)
{
    root = new bitree;
    root->info = BLOCKED;
    root->false_child = nullptr;
    root->true_child = nullptr;
    bitree *queue[TABLE_LEN] = {0};
    int front = 0,rear = 0;
    queue[0] = root;
    for(int i = 1;i < TABLE_LEN;i++)
    {
        rear++;
        queue[rear] = new bitree;
        queue[rear]->info = Condition_table[i];
        queue[rear]->true_child = nullptr;
        queue[rear]->false_child = nullptr;

        int parent_index = (i+1)/2 - 1;
        if(i & 1)
        {
            
            queue[parent_index]->false_child = queue[rear];
        }
        else{
            queue[parent_index]->true_child = queue[rear];
            front++;
        }
    }
    clog << "决策树建立成功" << endl;
}

TREE_ITEM Decision_tree::Check_condition(bitree *condition)
{
    if(condition == nullptr) return NO_MEAN;
    if(condition->true_child == nullptr && condition->false_child == nullptr)
    {
        return condition->info;
    }

    TREE_ITEM state = condition->info;
    switch(state)
    {
        #if DECISION_DEBUG
        char ans;
        case BLOCKED:
            cout << "道路堵塞？[y/n]" << endl;
            cin >> ans;
            (ans == 'y')? state = Check_condition(condition->true_child):state = Check_condition(condition->false_child);
            break;
        case GOAL_REACHED:
            cout << "到达目标？[y/n]" << endl;
            cin >> ans;
            (ans == 'y')? state = Check_condition(condition->true_child):state = Check_condition(condition->false_child);
            break;
        case LEFT_CLEAR:
            cout << "左方通畅？[y/n]" << endl;
            cin >> ans;
            (ans == 'y')? state = Check_condition(condition->true_child):state = Check_condition(condition->false_child);
            break;
        case RIGHT_CLEAR:
            cout << "右方通畅？[y/n]" << endl;
            cin >> ans;
            (ans == 'y')? state = Check_condition(condition->true_child):state = Check_condition(condition->false_child);
            break;
        case NO_MEAN:
            return NO_MEAN;
        #else
        case BLOCKED:
            break;
        case GOAL_REACHED:
            break;
        case LEFT_CLEAR:
            break;
        case RIGHT_CLEAR:
            break;
        #endif
    }
    return state;
}

TREE_ITEM Decision_tree::Make_decision(void)
{
    TREE_ITEM decision =  Check_condition(root);
    switch (decision)
    {
        #if DECISION_DEBUG
        case FORWARD:
            cout << "前进" << endl;
            break;
        case STOP:
            cout << "停止" << endl;
            break;
        case BACKWARD:
            cout << "后退" << endl;
            break;
        case TURN_LEFT:
            cout << "左转" << endl;
            break;
        case TURN_RIGHT:
            cout << "右转" << endl;
            break;
        
        default:
            break;
        #else
        case FORWARD:

            break;
        case STOP:

            break;
        case BACKWARD:
            
            break;
        case TURN_LEFT:
            
            break;
        case TURN_RIGHT:
            
            break;
        
        default:
            break;
        #endif
    }
    return decision;
}

TREE_ITEM Decision_tree::Make_decision(bool blocked, bool goal_reached,
                                      bool left_clear, bool right_clear) const
{
    if (goal_reached)
        return STOP;
    if (!blocked)
        return FORWARD;
    if (left_clear)
        return TURN_LEFT;
    if (right_clear)
        return TURN_RIGHT;

    // Reversing is unsafe unless rear clearance is measured, so stop here.
    return STOP;
}

ObstacleClearance Decision_tree::Measure_clearance(const std::vector<RADAR>& points) const
{
    ObstacleClearance result;
    result.front = std::numeric_limits<double>::infinity();
    result.left = std::numeric_limits<double>::infinity();
    result.right = std::numeric_limits<double>::infinity();
    result.rear = std::numeric_limits<double>::infinity();
    result.sector_clearance.fill(std::numeric_limits<double>::infinity());
    result.sector_seen.fill(false);

    for (const RADAR& point : points) {
        const double distance = std::hypot(point.x, point.y);
        const double bearing = std::atan2(point.y, point.x);
        int sector = static_cast<int>(std::lround(bearing / (ROBOT_PI / 4.0)));
        sector = (sector % 8 + 8) % 8;
        result.sector_clearance[sector] =
            std::min(result.sector_clearance[sector], distance);
        result.sector_seen[sector] = true;
        if (std::fabs(bearing) <= ROBOT_DEG_TO_RAD(ROBOT_SCAN_FRONT_HALF_ANGLE_DEG)) {
            result.front = std::min(result.front, distance);
            result.front_seen = true;
        } else if (bearing >= ROBOT_DEG_TO_RAD(ROBOT_SCAN_SIDE_MIN_ANGLE_DEG) &&
                   bearing <= ROBOT_DEG_TO_RAD(ROBOT_SCAN_SIDE_MAX_ANGLE_DEG)) {
            result.left = std::min(result.left, distance);
            result.left_seen = true;
        } else if (bearing <= -ROBOT_DEG_TO_RAD(ROBOT_SCAN_SIDE_MIN_ANGLE_DEG) &&
                   bearing >= -ROBOT_DEG_TO_RAD(ROBOT_SCAN_SIDE_MAX_ANGLE_DEG)) {
            result.right = std::min(result.right, distance);
            result.right_seen = true;
        } else if (std::fabs(bearing) >= ROBOT_DEG_TO_RAD(ROBOT_SCAN_REAR_MIN_ANGLE_DEG)) {
            result.rear = std::min(result.rear, distance);
            result.rear_seen = true;
        }
    }
    return result;
}

TREE_ITEM Decision_tree::Make_decision(const Environmental_map& map,
                                       int robot_x, int robot_y,
                                       double odom_x, double odom_y, double yaw_rad,
                                       const ObstacleClearance& clearance,
                                       bool fresh_scan,
                                       double resolution, double reverse_distance)
{
    const double side_clear_distance = ROBOT_SIDE_CLEAR_DISTANCE_M;
    const bool left_clear = clearance.left_seen &&
                            clearance.left >= side_clear_distance;
    const bool right_clear = clearance.right_seen &&
                             clearance.right >= side_clear_distance;

    const int region_size = resolution > 0.0
        ? std::max(1, static_cast<int>(
            std::ceil(ROBOT_MAP_REGION_SIZE_M / resolution))) : 1;
    const int region_x = std::max(0, robot_x / region_size);
    const int region_y = std::max(0, robot_y / region_size);
    const int region_key = region_y * 1000 + region_x;
    if (!have_last_region_ || region_key != last_region_key_) {
        ++region_visits_[region_key];
        last_region_key_ = region_key;
        have_last_region_ = true;
    }

    if (!clearance.front_seen) {
        escape_phase_ = EscapePhase::Hold;
        return STOP;
    }

    if (fresh_scan) {
        while (recent_front_clearance_.Len() >= ROBOT_FRONT_FILTER_SAMPLES) {
            RADAR discarded{};
            recent_front_clearance_.DeQueue(discarded);
        }
        recent_front_clearance_.EnQueue(RADAR{
            static_cast<float>(clearance.front), 0.0f});
    }
    float conservative_front = static_cast<float>(clearance.front);
    recent_front_clearance_.GetMinX(conservative_front);

    const bool front_open = clearance.front >= ROBOT_FRONT_OPEN_DISTANCE_M;
    const auto clear_front_history = [&]() {
        while (recent_front_clearance_.Len() > 0) {
            RADAR discarded{};
            recent_front_clearance_.DeQueue(discarded);
        }
    };
    if (escape_phase_ == EscapePhase::Hold) {
        if (front_open || left_clear || right_clear) {
            escape_phase_ = EscapePhase::Normal;
            clear_front_history();
            conservative_front = static_cast<float>(clearance.front);
            blocked_cycles_ = 0;
        } else {
            return STOP;
        }
    }

    // Compare left/right exits using both scan clearance and accumulated map history.
    const auto side_score = [&](int direction, double minimum_clearance) {
        if (resolution <= 0.0)
            return -std::numeric_limits<double>::infinity();
        const int sector = direction > 0 ? 2 : 6;
        if (!clearance.sector_seen[sector] ||
            clearance.sector_clearance[sector] < minimum_clearance) {
            return -std::numeric_limits<double>::infinity();
        }

        const double heading = yaw_rad + direction *
            ROBOT_DEG_TO_RAD(ROBOT_SIDE_EXIT_ANGLE_DEG);
        const double dx = std::cos(heading);
        const double dy = std::sin(heading);
        const double lateral_x = -dy;
        const double lateral_y = dx;
        double score = std::min(clearance.sector_clearance[sector],
                                ROBOT_MAP_CLEARANCE_SCORE_CAP_M) *
                       ROBOT_MAP_CLEARANCE_SCORE_WEIGHT;
        int previous_route_region = -1;

        // Favor directions with an open mapped corridor or a nearby unexplored frontier.
        const int route_steps = static_cast<int>(std::ceil(
            ROBOT_MAP_ROUTE_LOOKAHEAD_M / ROBOT_MAP_ROUTE_STEP_M));
        const int route_half_width_cells = static_cast<int>(std::ceil(
            ROBOT_MAP_ROUTE_HALF_WIDTH_M / resolution));
        for (int step = 1; step <= route_steps; ++step) {
            const double distance = step * ROBOT_MAP_ROUTE_STEP_M;
            const int center_x = static_cast<int>(std::lround(
                robot_x + dx * distance / resolution));
            const int center_y = static_cast<int>(std::lround(
                robot_y + dy * distance / resolution));
            int unknown_cells = 0;
            bool occupied_ahead = false;
            for (int lateral = -route_half_width_cells;
                 lateral <= route_half_width_cells; ++lateral) {
                const int x = static_cast<int>(std::lround(
                    center_x + lateral_x * lateral));
                const int y = static_cast<int>(std::lround(
                    center_y + lateral_y * lateral));
                const int state = map.Read_state(x, y);
                if (state == 1 || state == 3) {
                    occupied_ahead = true;
                    break;
                }
                if (state == 0)
                    ++unknown_cells;
            }
            if (occupied_ahead) {
                score -= (route_steps + 1 - step) * ROBOT_MAP_OCCUPIED_STEP_PENALTY;
                break;
            }

            score += unknown_cells > 0 ? ROBOT_MAP_UNKNOWN_SCORE : ROBOT_MAP_FREE_SCORE;
            const int route_region_x = std::max(0, center_x / region_size);
            const int route_region_y = std::max(0, center_y / region_size);
            const int route_key = route_region_y * 1000 + route_region_x;
            if (route_key != previous_route_region) {
                const auto visits = region_visits_.find(route_key);
                if (visits != region_visits_.end())
                    score -= std::min(visits->second, 5) * ROBOT_MAP_VISIT_PENALTY;
                previous_route_region = route_key;
            }
        }
        return score;
    };

    const auto choose_turn_direction = [&](double minimum_clearance, bool allow_alternate_tie) {
        const double left_score = side_score(1, minimum_clearance);
        const double right_score = side_score(-1, minimum_clearance);
        const bool left_valid = std::isfinite(left_score);
        const bool right_valid = std::isfinite(right_score);
        if (!left_valid && !right_valid)
            return 0;
        if (left_valid && !right_valid)
            return 1;
        if (right_valid && !left_valid)
            return -1;
        if (std::fabs(left_score - right_score) < ROBOT_MAP_TURN_SCORE_TIE_MARGIN) {
            if (!allow_alternate_tie &&
                ((turn_direction_ > 0 && left_valid) ||
                 (turn_direction_ < 0 && right_valid))) {
                return turn_direction_;
            }
            const int selected = prefer_left_ ? 1 : -1;
            if (allow_alternate_tie)
                prefer_left_ = !prefer_left_;
            return selected;
        }
        return left_score > right_score ? 1 : -1;
    };

    const auto enter_turn = [&](int direction, double target_angle_deg,
                                double max_angle_deg, bool is_escape) {
        if (direction == 0)
            return false;
        turn_direction_ = direction;
        escape_phase_ = EscapePhase::Turn;
        accumulated_turn_ = 0.0;
        turn_target_angle_rad_ = ROBOT_DEG_TO_RAD(target_angle_deg);
        turn_max_angle_rad_ = ROBOT_DEG_TO_RAD(max_angle_deg);
        turn_is_escape_ = is_escape;
        last_turn_yaw_ = yaw_rad;
        turn_ticks_ = 0;
        return true;
    };

    const auto begin_turn = [&]() {
        return enter_turn(choose_turn_direction(ROBOT_TURN_CLEARANCE_MIN_M, true),
                          ROBOT_ESCAPE_TURN_ANGLE_DEG,
                          ROBOT_ESCAPE_MAX_TURN_ANGLE_DEG, true);
    };

    if (escape_phase_ == EscapePhase::Reverse) {
        ++reverse_ticks_;
        const double backed_distance = -(
            (odom_x - reverse_start_x_) * std::cos(reverse_start_yaw_) +
            (odom_y - reverse_start_y_) * std::sin(reverse_start_yaw_));
        const double remaining = std::max(ROBOT_ESCAPE_MIN_REMAINING_M,
                                          reverse_distance - backed_distance);
        const bool rear_path_safe = clearance.rear_seen &&
            clearance.rear >= remaining + ROBOT_REAR_CLEARANCE_MARGIN_M &&
            reverse_corridor_is_free(map, robot_x, robot_y, yaw_rad,
                                     resolution, remaining);

        if (backed_distance >= reverse_distance || !rear_path_safe) {
            if (backed_distance < ROBOT_ESCAPE_MIN_REVERSE_PROGRESS_M) {
                escape_phase_ = EscapePhase::Hold;
                return STOP;
            }
            if (!begin_turn()) {
                escape_phase_ = EscapePhase::Hold;
                return STOP;
            }
        } else if (reverse_ticks_ > ROBOT_REVERSE_TIMEOUT_TICKS) {
            escape_phase_ = EscapePhase::Hold;
            return STOP;
        } else {
            return BACKWARD;
        }
    }

    if (escape_phase_ == EscapePhase::Turn) {
        ++turn_ticks_;
        const double yaw_delta = wrapped_angle_delta(yaw_rad - last_turn_yaw_);
        accumulated_turn_ += std::fabs(yaw_delta);
        last_turn_yaw_ = yaw_rad;

        const bool front_ready = turn_is_escape_
            ? front_open
            : clearance.front >= ROBOT_FRONT_STOP_DISTANCE_M;
        if (accumulated_turn_ >= turn_target_angle_rad_ && front_ready) {
            escape_phase_ = EscapePhase::Normal;
            clear_front_history();
            blocked_cycles_ = 0;
            return FORWARD;
        }
        if (turn_ticks_ > ROBOT_TURN_TIMEOUT_TICKS ||
            accumulated_turn_ >= turn_max_angle_rad_) {
            escape_phase_ = EscapePhase::Hold;
            return STOP;
        }
        if (accumulated_turn_ >= turn_target_angle_rad_ && !front_ready) {
            turn_target_angle_rad_ = std::min(
                turn_max_angle_rad_, turn_target_angle_rad_ +
                ROBOT_DEG_TO_RAD(ROBOT_AVOID_TURN_INCREMENT_DEG));
        }
        return turn_direction_ > 0 ? TURN_LEFT : TURN_RIGHT;
    }

    if (conservative_front >= ROBOT_FRONT_STOP_DISTANCE_M) {
        blocked_cycles_ = 0;
        return FORWARD;
    }

    if (left_clear || right_clear) {
        const int direction = choose_turn_direction(side_clear_distance, false);
        if (direction > 0) {
            blocked_cycles_ = 0;
            enter_turn(direction, ROBOT_AVOID_TURN_ANGLE_DEG,
                       ROBOT_AVOID_TURN_MAX_ANGLE_DEG, false);
            return direction > 0 ? TURN_LEFT : TURN_RIGHT;
        }
        if (direction < 0) {
            blocked_cycles_ = 0;
            enter_turn(direction, ROBOT_AVOID_TURN_ANGLE_DEG,
                       ROBOT_AVOID_TURN_MAX_ANGLE_DEG, false);
            return direction > 0 ? TURN_LEFT : TURN_RIGHT;
        }
    }

    // Require a persistent dead-end indication before starting a recovery maneuver.
    if (blocked_cycles_ < ROBOT_DEAD_END_CONFIRM_SCANS) {
        if (fresh_scan)
            ++blocked_cycles_;
        if (blocked_cycles_ < ROBOT_DEAD_END_CONFIRM_SCANS)
            return STOP;
    }

    const double required_rear_clearance =
        reverse_distance + ROBOT_REAR_CLEARANCE_MARGIN_M;
    if (clearance.rear_seen && clearance.rear >= required_rear_clearance &&
        reverse_corridor_is_free(map, robot_x, robot_y, yaw_rad,
                                 resolution, reverse_distance)) {
        escape_phase_ = EscapePhase::Reverse;
        reverse_start_x_ = odom_x;
        reverse_start_y_ = odom_y;
        reverse_start_yaw_ = yaw_rad;
        reverse_ticks_ = 0;
        blocked_cycles_ = 0;
        return BACKWARD;
    }

    return STOP;
}

VelocityCommand Decision_tree::Command_for(TREE_ITEM action) const
{
    switch (action) {
        case FORWARD:     return VelocityCommand{ROBOT_FORWARD_SPEED_MPS, 0.0, 0.0};
        case BACKWARD:    return VelocityCommand{ROBOT_REVERSE_SPEED_MPS, 0.0, 0.0};
        case TURN_LEFT:   return VelocityCommand{0.0, 0.0, ROBOT_TURN_SPEED_RADPS};
        case TURN_RIGHT:  return VelocityCommand{0.0, 0.0, -ROBOT_TURN_SPEED_RADPS};
        case STOP:
        default:          return VelocityCommand{};
    }
}

KD_Tree::KD_Tree(void)
{
    root = nullptr;
}

void KD_Tree::Add_data(RADAR data)
{
    if(root == nullptr)
    {
        root = new node;
        root->data = data;
        root->lchild = nullptr;
        root->rchild = nullptr;
        return;
    }

    node *p = root,*q;
    int tag = 1;
    int flag = 0;
    while(p)
    {
        float feature_data = (tag == 1)? data.x:data.y;
        float featuer_cmp = (tag == 1)? p->data.x:p->data.y;

        q = p;

        if(feature_data < featuer_cmp)
        {
            p = p->lchild;
            flag = 1;
        }
        else{
            p = p->rchild;
            flag = 2;
        }

        tag = -tag;
    }

    if(flag == 1)
    {
        q->lchild = new node;
        p = q->lchild;
    }
    else{
        q->rchild = new node;
        p = q->rchild;
    }

    p->data = data;
    p->lchild = nullptr;
    p->rchild = nullptr;

    return;
}
