#include <iostream>
#include <vector>
#include <string>
#include <unordered_map>
#include <fstream>
#include <sstream>
#include <algorithm>
#include <unordered_set>
#include <functional>
#include <deque>

#include <windows.h>

using namespace std;

// 元件庫的 Buffer 屬性
struct LibBuffer {
	string name;				  // 例如: REALBUF_X8
	int type;					  // buffer編號
	double area;					  // 面積 (SIZE W BY H 計算而得)
	int max_fanout;				  // 最大 fanout 限制
	vector<double> ss_delay_table; // 不同 fanout 對應的 SS delay
	vector<double> ff_delay_table; // 不同 fanout 對應的 FF delay
};

// 時序路徑 (Data Path)
struct DataPath {
	string launch_ff;
	string capture_ff;
	double ss_data_delay;
	double ff_data_delay;
	double setup_slack = 0.0f;
	double hold_slack = 0.0f;
};

// 樹狀結構節點
struct Node {
	string name;             // 元件名稱，例如: BUF_0, FF_37, NEW_BUF_0
	int type;                // ROOT_CLOCK = -1, FLIP_FLOP = 0

	// clock tree拓樸
	Node* CTparent = nullptr;
	vector<Node*> CTchildren;

	// clock tree拓樸
	pair<Node*, double> G_up;
	vector<pair<Node*, double>> G_not_up;


	// 本身元件的延遲 (根據 children 數量從 Library 查表得出)
	double ss_delay = 0.0;
	double ff_delay = 0.0;

	// 累積延遲 (從 Root 走到此節點的總延遲 D_clk)
	// 用於計算 D_clk_launch 與 D_clk_capture 以求出 Skew
	double acc_ss_delay = 0.0;
	double acc_ff_delay = 0.0;
};

// 儲存單一負權重環的所有詳細資訊
struct CycleInfo {
	vector<Node*> path;           // 環的節點順序 (例如 A -> B -> C)
	double total_weight;          // 環的總負權重
	vector<Node*> upward_starts;  // 紀錄這個環裡面，哪些節點是 Upward Arc 的出發點
};




//全域變數
double clock_period = 0.0;    // T_clk
double t_setup = 0.0;         // 0.08 * T_clk
double t_hold = 0.0;          // 0.05 * T_clk
// 元件庫
unordered_map<string, LibBuffer> buffer_libs;
// 依照面積由小到大排序的 Buffer 陣列 (index 0 為最小)
vector<LibBuffer> sorted_buffer_libs;
// 所有的 Data Path 延遲資訊
vector<DataPath> data_paths;
// 用於快速透過名稱搜尋 Node
unordered_map<string, Node*> node_map;
// 指向 Clock Tree 的根節點
Node* root_node = nullptr;
// 所有負權重環
vector<CycleInfo> negative_cycles;
// 儲存最終選出來，用來打破所有負環的最少 upward_start 節點
vector<Node*> selected_upward_nodes;
// 全域變數：用來替新插入的 Buffer 命名
int new_buf_counter = 0;

//function

// 讀取 delay
void read_delay_rpt(const string& filename, bool is_ss) {
	ifstream fin(filename);

	string line;
	// 因為 SS 和 FF 的 path 順序與數量通常完全一樣，我們用一個 index 來對應 FF 的更新
	int path_index = 0;
	bool is_first_file = data_paths.empty(); // 如果 vector 是空的，代表是第一次讀檔 (SS)

	while (getline(fin, line)) {
		if (line.empty()) continue;

		// 1. 讀取 Clock Period 
		if (line.find("Clock Period") != string::npos) {
			size_t colon_pos = line.find(':');
			if (colon_pos != string::npos) {
				clock_period = stof(line.substr(colon_pos + 1));
				//設定 Setup / Hold 的全域基準時間
				t_setup = 0.08f * clock_period;
				t_hold = 0.05f * clock_period;
			}
			continue;
		}

		// 2. 略過標題行與分隔線
		if (line.find("#Path") != string::npos || line.find("---") != string::npos) {
			continue;
		}

		// 3. 處理 Data Path 行 (例如: Path1 : FF_5 -> FF_12 0.162)
		// 把 ':' 和 '->' 替換成空白
		string processed_line = line;
		size_t pos;
		while ((pos = processed_line.find(':')) != string::npos) processed_line.replace(pos, 1, " ");
		while ((pos = processed_line.find("->")) != string::npos) processed_line.replace(pos, 2, "  ");

		// 替換後的字串格式會變成: Path1 FF_5 FF_12 0.162
		stringstream ss(processed_line);
		string path_name, launch_ff, capture_ff;
		double delay_val;

		if (ss >> path_name >> launch_ff >> capture_ff >> delay_val) {
			if (is_first_file) {
				// 第一次讀檔 (通常是 SS_delay.rpt)，建立新的 DataPath 物件
				DataPath dp;
				dp.launch_ff = launch_ff;
				dp.capture_ff = capture_ff;
				if (is_ss) dp.ss_data_delay = delay_val;
				else dp.ff_data_delay = delay_val;

				data_paths.push_back(dp);
			}
			else {
				// 第二次讀檔 (通常是 FF_delay.rpt)，直接更新既有物件
				if (path_index < data_paths.size()) {
					if (is_ss) data_paths[path_index].ss_data_delay = delay_val;
					else data_paths[path_index].ff_data_delay = delay_val;
				}
				path_index++;
			}
		}
	}

	fin.close();
	//return true;
}

// 解析字串兩端的空白字元 (Helper function)
string trim(const string& str) {
	size_t first = str.find_first_not_of(" \t\r\n");
	if (string::npos == first) {
		return "";
	}
	size_t last = str.find_last_not_of(" \t\r\n");
	return str.substr(first, (last - first + 1));
}

// 讀取 Buffer Library 測資並建立 buffer_libs map 與排序陣列
void parse_buffer_library(const string& filename) {
	ifstream file(filename);
	if (!file.is_open()) {
		cerr << "Error: 無法開啟檔案 " << filename << "\n";
		return;
	}

	string line;
	LibBuffer current_buf;
	bool in_cell_block = false;

	vector<LibBuffer> temp_bufs; // 用來暫存讀進來的 Buffer

	while (getline(file, line)) {
		line = trim(line); // 沿用之前寫好的 trim 函式
		if (line.empty()) continue;

		// 1. 偵測 Cell 區塊開頭
		if (line.find("cell") == 0) {
			in_cell_block = true;
			current_buf = LibBuffer(); // 初始化一個乾淨的 struct

			// 提取括號內的字串作為 Buffer 名稱
			size_t start = line.find('(');
			size_t end = line.find(')');
			if (start != string::npos && end != string::npos) {
				current_buf.name = trim(line.substr(start + 1, end - start - 1));
			}
		}
		// 2. 處理 Cell 區塊內的屬性
		else if (in_cell_block) {
			if (line.find("SIZE") == 0) {
				stringstream ss(line);
				string token, by_str;
				double width, height;
				ss >> token >> width >> by_str >> height;
				current_buf.area = width * height;
			}
			else if (line.find("SS_DELAY") == 0) {
				stringstream ss(line);
				string token;
				double delay;
				ss >> token;
				while (ss >> delay) {
					current_buf.ss_delay_table.push_back(delay);
				}
				current_buf.max_fanout = current_buf.ss_delay_table.size();
			}
			else if (line.find("FF_DELAY") == 0) {
				stringstream ss(line);
				string token;
				double delay;
				ss >> token;
				while (ss >> delay) {
					current_buf.ff_delay_table.push_back(delay);
				}
			}
			else if (line.find("}") == 0) {
				// 3. 偵測到區塊結束，先丟進暫存陣列
				temp_bufs.push_back(current_buf);
				in_cell_block = false;
			}
		}
	}
	file.close();

	// =========================================================
	// 核心修改：依照面積 (Area) 由小到大進行排序
	// =========================================================
	sort(temp_bufs.begin(), temp_bufs.end(), [](const LibBuffer& a, const LibBuffer& b) {
		return a.area < b.area;
	});

	// 清空全域變數確保乾淨
	sorted_buffer_libs.clear();
	buffer_libs.clear();

	// 賦予新的 Type ID 並寫入全域變數
	for (int i = 0; i < temp_bufs.size(); ++i) {
		// type 從 1 開始編號 (因為 0 保留給 FLIP_FLOP)
		// 這樣 sorted_buffer_libs[type - 1] 就會剛好是這顆 Buffer！
		temp_bufs[i].type = i + 1;

		sorted_buffer_libs.push_back(temp_bufs[i]);
		buffer_libs[temp_bufs[i].name] = temp_bufs[i];
	}

	cout << "Buffer Library 解析與排序完成！共讀取了 " << sorted_buffer_libs.size() << " 種 Buffer 型號。\n";
}

// 讀取 Clock Tree 測資並建立 node_map 與拓樸關係
void parse_clock_tree(const string& filename) {
	ifstream file(filename);
	if (!file.is_open()) {
		cerr << "Error: 無法開啟檔案 " << filename << "\n";
		return;
	}

	string line;
	// 用於追蹤每一層的「最新節點」，假設樹的深度不會超過 1000
	vector<Node*> depth_tracker(1000, nullptr);

	while (getline(file, line)) {
		line = trim(line);
		if (line.empty()) continue;

		// 1. 處理 Root 節點
		if (line.find("Root:") == 0) {
			size_t pos = line.find(":");
			string root_name = trim(line.substr(pos + 1));

			root_node = new Node();
			root_node->name = root_name;
			root_node->type = -1; // ROOT_CLOCK = -1

			node_map[root_name] = root_node;
			depth_tracker[0] = root_node; // 深度 0 為 Root
			continue;
		}

		// 2. 處理一般節點 (Buffer 或 FF)
		// 格式範例: [1] BUF_0 (REALBUF_X8) 或 [3] FF_37 (FIFO) (SINK)
		size_t bracket_start = line.find('[');
		size_t bracket_end = line.find(']');

		if (bracket_start != string::npos && bracket_end != string::npos) {
			// 解析深度 Depth
			int depth = stoi(line.substr(bracket_start + 1, bracket_end - bracket_start - 1));

			// 尋找括號擷取元件名稱與 Library 名稱
			size_t paren_start = line.find('(', bracket_end);
			size_t paren_end = line.find(')', paren_start);

			string node_name = trim(line.substr(bracket_end + 1, paren_start - bracket_end - 1));
			string lib_name = trim(line.substr(paren_start + 1, paren_end - paren_start - 1));
			bool is_sink = (line.find("(SINK)") != string::npos);

			// 建立新節點
			Node* new_node = new Node();
			new_node->name = node_name;

			// 判斷 type (如果是 SINK 或 FIFO 設為 0，其餘為 Buffer)
			if (is_sink || lib_name == "FIFO") {
				new_node->type = 0; // FLIP_FLOP
			}
			else {
				// 從已經建好的 buffer_libs 中尋找對應的型號並賦予 type ID
				auto it = buffer_libs.find(lib_name);
				if (it != buffer_libs.end()) {
					new_node->type = it->second.type;
				}
				else {
					cerr << "Warning: 找不到 Buffer library 型號 " << lib_name << "\n";
					new_node->type = -99; // 標記為未知的錯誤 type
				}
			}

			// 建立拓樸連結 (Parent <-> Child)
			Node* parent_node = depth_tracker[depth - 1];
			if (parent_node != nullptr) {
				new_node->CTparent = parent_node;
				parent_node->CTchildren.push_back(new_node);
			}

			// 更新 Map 與 Tracker
			node_map[node_name] = new_node;
			depth_tracker[depth] = new_node;
		}
	}
	file.close();
	cout << "Clock Tree 解析完成！共讀取了 " << node_map.size() << " 個節點。\n";
}

// 建立 Constraint Graph (G)，包含 FF 節點以支援 Sink Isolation
void build_constraint_graph() {
	int tree_edge_count = 0;
	int constraint_edge_count = 0;
	int updated_edge_count = 0;

	// 輔助函式：加入新邊或更新既有邊的權重 (取較小值)
	auto add_or_update_edge = [&](Node* src, Node* dst, double weight) -> bool {
		if (src->G_up.first == dst) {
			src->G_up.second = min(src->G_up.second, weight);
			return false;
		}

		for (auto& edge : src->G_not_up) {
			if (edge.first == dst) {
				edge.second = min(edge.second, weight);
				return false;
			}
		}

		src->G_not_up.push_back({ dst, weight });
		return true;
	};

	// 階段一：建立基於 Clock Tree 的 Tree Edges (包含 Buffer 與 FF)
	for (const auto& pair_kv : node_map) {
		Node* node = pair_kv.second;

		// 只有 Buffer (type > 0) 與 FF (type == 0) 才是 Graph 的 Vertex
		if (node->type < 0) continue;

		// 設定 G_up (連向 Parent，權重 0.0)
		if (node->CTparent != nullptr && node->CTparent->type >= 0) {
			node->G_up = { node->CTparent, 0.0 };
		}

		// 設定 G_not_up (連向 Children，權重 0.0)
		for (Node* child : node->CTchildren) {
			if (child->type >= 0) {
				node->G_not_up.push_back({ child, 0.0 });
				tree_edge_count++;
			}
		}
	}

	// 階段二：建立基於 Data Path 的 Constraint Edges (直接連在 FF 之間)
	// -------------------------------------------------------------------------
	// 邊權重直接使用 slack 值：
	//   weight = slack（負值代表違規）
	//   Setup arc (launch_ff -> capture_ff)：weight = setup_slack
	//   Hold  arc (capture_ff -> launch_ff)：weight = hold_slack
	// SPFA 尋找的是總權重為負的環，即存在時序違規的迴圈。
	// -------------------------------------------------------------------------
	for (const DataPath& dp : data_paths) {
		Node* launch_ff = nullptr;
		Node* capture_ff = nullptr;
		auto it_l = node_map.find(dp.launch_ff);
		auto it_c = node_map.find(dp.capture_ff);
		if (it_l != node_map.end()) launch_ff = it_l->second;
		if (it_c != node_map.end()) capture_ff = it_c->second;

		if (launch_ff == nullptr || capture_ff == nullptr) {
			cerr << "Warning: DataPath 找不到對應的 FF 節點 ("
			     << dp.launch_ff << " -> " << dp.capture_ff << ")\n";
			continue;
		}

		// Setup Constraint Arc：launch_ff -> capture_ff，weight = setup_slack
		if (add_or_update_edge(launch_ff, capture_ff, dp.setup_slack))
			constraint_edge_count++;
		else
			updated_edge_count++;

		// Hold Constraint Arc：capture_ff -> launch_ff，weight = hold_slack
		if (add_or_update_edge(capture_ff, launch_ff, dp.hold_slack))
			constraint_edge_count++;
		else
			updated_edge_count++;
	}

	cout << "--- Constraint Graph (G) 建立完成 ---\n";
	cout << "總計寫入 Tree Edges: " << tree_edge_count << " 條\n";
	cout << "總計新增 Constraint Edges: " << constraint_edge_count << " 條\n";
	cout << "觸發權重更新次數: " << updated_edge_count << " 次\n\n";
}

// 1. 更新整棵 Clock Tree 的累積延遲 (D_clk)
// 使用 DFS (深度優先搜尋) 從 Root 往下遍歷
// =================================================================
// 內部輔助遞迴函式：負責實際的 DFS 遍歷與延遲計算
// (這跟你原本寫的邏輯一模一樣，只是改個名字當作內部呼叫用)
// =================================================================
void dfs_update_delays(Node* current, double incoming_acc_ss, double incoming_acc_ff) {
	if (current == nullptr) return;

	// A. 計算自身延遲 (Buffer 需要查表，Root 和 FF 延遲為 0)
	if (current->type > 0) { // type > 0 代表是 Buffer
		int fanout = current->CTchildren.size();

		LibBuffer* lib = nullptr;
		// 直接透過 type - 1 作為 index 取得 Buffer 資訊，時間複雜度 O(1)
		if (current->type > 0 && current->type <= sorted_buffer_libs.size()) {
			lib = &sorted_buffer_libs[current->type - 1];
		}

		if (lib != nullptr && fanout > 0) {
			int idx = min(fanout, lib->max_fanout) - 1;
			current->ss_delay = lib->ss_delay_table[idx];
			current->ff_delay = lib->ff_delay_table[idx];
		}
		else {
			current->ss_delay = 0.0;
			current->ff_delay = 0.0;
		}
	}
	else {
		current->ss_delay = 0.0;
		current->ff_delay = 0.0;
	}

	// B. 更新累積延遲 (父節點累積 + 自身延遲)
	current->acc_ss_delay = incoming_acc_ss + current->ss_delay;
	current->acc_ff_delay = incoming_acc_ff + current->ff_delay;

	// C. 遞迴往下傳遞給所有子節點
	for (Node* child : current->CTchildren) {
		dfs_update_delays(child, current->acc_ss_delay, current->acc_ff_delay);
	}
}

// =================================================================
// 1. 更新指定節點及其子樹的累積延遲 (D_clk)
// 對外開放的介面：現在只需要傳入你要更新的起點 Node 即可
// =================================================================
void update_tree_delays(Node* start_node) {
	if (start_node == nullptr) return;

	double base_acc_ss = 0.0;
	double base_acc_ff = 0.0;

	// 如果傳入的不是 Root，它就有父節點。
	// 子樹的基準延遲必須從「父節點」繼承而來！
	if (start_node->CTparent != nullptr) {
		base_acc_ss = start_node->CTparent->acc_ss_delay;
		base_acc_ff = start_node->CTparent->acc_ff_delay;
	}

	// 開始遞迴更新子樹
	dfs_update_delays(start_node, base_acc_ss, base_acc_ff);
}
// 2. 計算所有 Data Path 的 Setup Slack 與 Hold Slack
void calculate_data_path_slack() {
	for (DataPath& dp : data_paths) {
		// 從 node_map 抓出 Launch FF 和 Capture FF 的節點指標
		if (node_map.find(dp.launch_ff) == node_map.end() ||
			node_map.find(dp.capture_ff) == node_map.end()) {
			cerr << "Warning: 找不到 DataPath 節點 " << dp.launch_ff << " -> " << dp.capture_ff << "\n";
			continue;
		}

		Node* launch_node = node_map[dp.launch_ff];
		Node* capture_node = node_map[dp.capture_ff];

		// --- SS Corner (Setup Time Check) ---
		// Skew = D_clk^capture - D_clk^launch
		double skew_ss = capture_node->acc_ss_delay - launch_node->acc_ss_delay;

		// Slack_setup = T_clk - T_setup - D_data + Skew
		dp.setup_slack = clock_period - t_setup - dp.ss_data_delay + skew_ss;

		// --- FF Corner (Hold Time Check) ---
		// Skew = D_clk^capture - D_clk^launch
		double skew_ff = capture_node->acc_ff_delay - launch_node->acc_ff_delay;

		// Slack_hold = D_data - T_hold - Skew
		dp.hold_slack = dp.ff_data_delay - t_hold - skew_ff;
	}
	cout << "Slack 計算完成！\n";
}


// =============================================================================
// find_negative_cycles()：使用 SPFA 偵測 Constraint Graph 中的負權重環
//
// 【設計策略：單步貪婪修復（Find-One-Fix-One）】
// 每次執行 SPFA，只要偵測到第一個負環就立即停止並回報。
// 外層迭代迴圈會在每輪 resize 後重新建圖、重新偵測，直到收斂。
// 此策略避免了一次枚舉所有環造成的搜尋空間爆炸，且對大型測資高效。
//
// 【權重語意】
//   邊的 weight = slack 值（直覺對應：負值 = 違規）
//   目標：找出總權重為負 (total_weight < 0) 的環，即存在時序違規的迴圈。
//
// 【SPFA 負環偵測原理】
//   若圖中不含負環，Bellman-Ford / SPFA 最多在 V-1 輪後收斂。
//   若某節點的入隊次數 count[v] > V，代表它被鬆弛了超過 V 次，
//   必定存在負環經過 v。
//
// 【圖可能不連通的處理】
//   初始時將所有節點的 dist 設為 0 並全部入隊，等同於加入一個虛擬超級源點
//   連到所有節點（邊權重 0），確保即使圖不連通，SPFA 也能掃遍全圖。
// =============================================================================
void find_negative_cycles() {
    negative_cycles.clear();

    // =========================================================================
    // Step 1：建立節點索引表
    // =========================================================================
    vector<Node*> vertices;
    unordered_map<Node*, int> v_index;

    for (const auto& kv : node_map) {
        Node* nd = kv.second;
        if (nd->type >= 0) {
            v_index[nd] = (int)vertices.size();
            vertices.push_back(nd);
        }
    }

    int V = (int)vertices.size();
    if (V == 0) return;

    cout << "\n--- 開始 SPFA 負環偵測 (節點數 = " << V << ") ---\n";

    // =========================================================================
    // Step 2：SPFA 初始化
    //   dist[i]     = 0（所有節點同時作為潛在源點）
    //   in_queue[i] = true（全部入隊，處理不連通圖）
    //   count[i]    = 0（記錄節點 i 的入隊次數，超過 V 代表負環）
    //   parent[i]   = -1（前驅節點索引，用於重建環路徑）
    // =========================================================================
    const double INF = 1e18;
    vector<double> dist(V, 0.0);
    vector<bool>   in_queue(V, true);
    vector<int>    count(V, 0);
    vector<int>    parent(V, -1);

    deque<int> q;
    for (int i = 0; i < V; ++i) q.push_back(i);

    // =========================================================================
    // Step 3：SPFA 主迴圈
    //   鬆弛條件：dist[u] + w(u->v) < dist[v]
    //   偵測條件：count[v] > V
    // =========================================================================
    int neg_cycle_entry = -1; // 偵測到負環時，環上某節點的索引

    while (!q.empty() && neg_cycle_entry == -1) {
        int u = q.front();
        q.pop_front();
        in_queue[u] = false;

        Node* u_node = vertices[u];

        // 走訪 u 的所有出邊（Upward Arc + Not-up Arcs）
        auto relax = [&](Node* v_node, double w) {
            if (neg_cycle_entry != -1) return; // 已找到，提早結束
            if (v_node == nullptr || v_node->type < 0) return;

            auto it = v_index.find(v_node);
            if (it == v_index.end()) return;
            int v = it->second;

            if (dist[u] + w < dist[v] - 1e-9) {
                dist[v]   = dist[u] + w;
                parent[v] = u;

                if (!in_queue[v]) {
                    in_queue[v] = true;
                    count[v]++;

                    // 偵測到負環：某節點入隊次數超過節點總數 V
                    if (count[v] > V) {
                        neg_cycle_entry = v;
                        return;
                    }

                    // SLF 優化（Shortest Label First）：
                    // 若新距離比隊首更小，插隊頭；否則入隊尾
                    if (!q.empty() && dist[v] < dist[q.front()]) {
                        q.push_front(v);
                    } else {
                        q.push_back(v);
                    }
                }
            }
        };

        if (u_node->G_up.first != nullptr)
            relax(u_node->G_up.first, u_node->G_up.second);
        for (const auto& edge : u_node->G_not_up)
            relax(edge.first, edge.second);
    }

    // =========================================================================
    // Step 4：未偵測到負環，提早結束
    // =========================================================================
    if (neg_cycle_entry == -1) {
        cout << "--- SPFA 結束：未發現負環，時序已收斂 ---\n\n";
        return;
    }

    // =========================================================================
    // Step 5：重建負環路徑
    //   從 neg_cycle_entry 沿 parent 往回走 V 步，確保進入環內（跳過可能的尾巴）
    //   接著再走一圈 V 步，收集環上所有節點
    // =========================================================================
    // 先往回走 V 步，確保落在環內
    int cycle_node = neg_cycle_entry;
    for (int i = 0; i < V; ++i) {
        if (parent[cycle_node] == -1) break;
        cycle_node = parent[cycle_node];
    }

    // 從確定在環內的節點出發，繞一圈收集路徑
    vector<Node*> cycle_path;
    {
        unordered_set<int> visited;
        int cur = cycle_node;
        while (visited.find(cur) == visited.end()) {
            visited.insert(cur);
            cycle_path.push_back(vertices[cur]);
            if (parent[cur] == -1) break;
            cur = parent[cur];
        }
        // cycle_path 現在是反向路徑（從 cycle_node 往前），反轉使其順向
        reverse(cycle_path.begin(), cycle_path.end());
    }

    if (cycle_path.size() < 2) {
        cout << "Warning: SPFA 偵測到負環但路徑重建失敗，跳過本輪修復。\n\n";
        return;
    }

    // =========================================================================
    // Step 6：計算環的總權重，並標記 Upward Arc 的起點
    // =========================================================================
    double total_weight = 0.0;
    vector<Node*> up_starts;
    int path_len = (int)cycle_path.size();

    for (int i = 0; i < path_len; ++i) {
        Node* src = cycle_path[i];
        Node* dst = cycle_path[(i + 1) % path_len];

        // 在 src 的出邊中查找指向 dst 的邊以取得權重
        double edge_w = 0.0;
        bool found = false;
        if (src->G_up.first == dst) {
            edge_w = src->G_up.second;
            found  = true;
            up_starts.push_back(src); // 標記此 Upward Arc 的起點
        } else {
            for (const auto& e : src->G_not_up) {
                if (e.first == dst) {
                    edge_w = e.second;
                    found  = true;
                    break;
                }
            }
        }

        if (found) total_weight += edge_w;
    }

    // 確認確實是負環（容差 1e-9）
    if (total_weight >= -1e-9) {
        cout << "Warning: 重建的環總權重為 " << total_weight << "（非負），可能是浮點誤差，跳過。\n\n";
        return;
    }

    // 必須包含至少一個 Upward Arc，才能透過 Buffer 調整來修復
    if (up_starts.empty()) {
        cout << "Warning: 找到負環但無 Upward Arc，無法自動修復（純 Constraint Edge 形成的環）。\n\n";
        return;
    }

    // =========================================================================
    // Step 7：存入 negative_cycles（單步策略：只存這一個環）
    // =========================================================================
    CycleInfo info;
    info.path          = cycle_path;
    info.total_weight  = total_weight;
    info.upward_starts = up_starts;
    negative_cycles.push_back(info);

    cout << "--- SPFA 結束：偵測到 1 個負環（總權重 = " << total_weight
         << "，含 " << up_starts.size() << " 個 Upward Arc 起點）---\n\n";
}

// 從所有的 negative_cycles 中，選出最少數量的 upward_starts 來涵蓋所有負環
void select_minimum_upward_nodes() {
	selected_upward_nodes.clear();
	if (negative_cycles.empty()) {
		cout << "目前沒有負環需要處理。\n";
		return;
	}

	int num_cycles = negative_cycles.size();

	// 1. 建立對照表與未覆蓋名單 (Set Cover 矩陣初始化)
	unordered_set<int> uncovered_cycles;               // 尚未被涵蓋的環 ID
	unordered_map<Node*, unordered_set<int>> node_to_cycles; // 每個 Node 可以涵蓋哪些環
	vector<vector<Node*>> cycle_to_nodes(num_cycles);  // 每個環包含哪些 Node

	for (int i = 0; i < num_cycles; ++i) {
		const vector<Node*>& up_starts = negative_cycles[i].upward_starts;

		// 防呆：如果這個負環沒有 Upward Arc，紀錄警告 (理論上需另作處理，此處先略過)
		if (up_starts.empty()) {
			cerr << "Warning: Cycle " << i << " 沒有 upward_starts，無法用此方法打破！\n";
			continue;
		}

		uncovered_cycles.insert(i);
		for (Node* node : up_starts) {
			node_to_cycles[node].insert(i);
			cycle_to_nodes[i].push_back(node);
		}
	}

	// 輔助函式：當我們「選定」一個節點時，把它能涵蓋的環從 uncovered_cycles 中剔除
	auto pick_node = [&](Node* node) {
		// 避免重複加入
		if (find(selected_upward_nodes.begin(), selected_upward_nodes.end(), node) == selected_upward_nodes.end()) {
			selected_upward_nodes.push_back(node);
			for (int cyc_idx : node_to_cycles[node]) {
				uncovered_cycles.erase(cyc_idx);
			}
		}
	};

	// =========================================================
	// 階段一：找出「必要節點 (Essential Nodes)」
	// 對應 Quine-McCluskey 中的 Essential Prime Implicants
	// 如果某個環「只有唯一一個」upward_start，那我們別無選擇，必選它！
	// =========================================================
	for (int i = 0; i < num_cycles; ++i) {
		if (uncovered_cycles.count(i) && cycle_to_nodes[i].size() == 1) {
			pick_node(cycle_to_nodes[i][0]);
		}
	}

	// =========================================================
	// 階段二：貪婪選擇 (Greedy Selection)
	// 針對剩下還沒被涵蓋的環，每次挑選「能涵蓋最多未涵蓋環」的節點
	// =========================================================
	while (!uncovered_cycles.empty()) {
		Node* best_node = nullptr;
		int max_covered_count = 0;

		// 掃描所有出現過的候選節點
		for (const auto& pair : node_to_cycles) {
			Node* current_node = pair.first;
			const unordered_set<int>& cycles_it_can_cover = pair.second;

			// 計算這個節點可以涵蓋多少個「目前還沒被涵蓋」的環
			int count = 0;
			for (int cyc_idx : cycles_it_can_cover) {
				if (uncovered_cycles.count(cyc_idx)) {
					count++;
				}
			}

			// 更新最佳人選
			if (count > max_covered_count) {
				max_covered_count = count;
				best_node = current_node;
			}
		}

		// 如果找不到能涵蓋剩餘環的節點，強制跳出避免無窮迴圈
		if (best_node == nullptr) break;

		// 選定這個最划算的節點
		pick_node(best_node);
	}

	// =========================================================
	// 輸出結果
	// =========================================================
	cout << "\n--- 最小 Upward Starts 覆蓋集合計算完成 ---\n";
	cout << "總共有 " << num_cycles << " 個負環。\n";
	cout << "選出了 " << selected_upward_nodes.size() << " 個關鍵節點即可打破所有環：\n";
	cout << "[ ";
	for (Node* n : selected_upward_nodes) {
		cout << n->name << " ";
	}
	cout << "]\n";
}

// 每次迭代前，清空所有節點的 G 圖邊緣資訊
void clear_constraint_graph() {
	for (const auto& pair : node_map) {
		Node* node = pair.second;
		node->G_up = { nullptr, 0.0 };
		node->G_not_up.clear();
	}
}

// 根據負環權重差異，執行 Buffer Sizing、動態 Insertion 與 FF 端點隔離
void resize_selected_buffers() {
	if (selected_upward_nodes.empty()) {
		cout << "沒有需要修改的節點。\n";
		return;
	}

	auto get_lib_delay = [](const LibBuffer& lib, int fanout) -> double {
		if (fanout <= 0) return 0.0;
		int idx = min(fanout, lib.max_fanout) - 1;
		return lib.ss_delay_table[idx];
	};

	int resize_count = 0;
	int insert_count = 0;
	int skip_count = 0;
	int isolation_count = 0;

	cout << "\n--- 開始執行進階時序修復 (統整版) ---\n";

	for (Node* node : selected_upward_nodes) {
		if (node->CTparent == nullptr) continue; // 確保不是 Root

		// 1. 計算最嚴重的違規量
		// total_weight < 0 代表違規，取 min 找出違規最深（負最多）的環
		double worst_violation = 0.0;
		for (const CycleInfo& cycle : negative_cycles) {
			if (find(cycle.upward_starts.begin(), cycle.upward_starts.end(), node) != cycle.upward_starts.end()) {
				worst_violation = min(worst_violation, cycle.total_weight);
			}
		}

		if (worst_violation >= -1e-5) continue;

		double required_delta = abs(worst_violation);
		double up_weight = node->G_up.second;
		double deficit = 0.0; // 統一紀錄 Sizing 後 (或無法 Sizing 時) 需要靠 Insertion 彌補的缺口

		// ========================================================
		// 2. Sizing 判斷與執行 (只針對 Buffer)
		// ========================================================
		if (node->type > 0) {
			int fanout = node->CTchildren.size();
			int current_idx = node->type - 1;
			double current_delay = node->ss_delay;
			int best_idx = current_idx;
			double target_delay = 0.0;

			if (abs(up_weight) <= 1e-5) {
				// 需要變慢
				target_delay = current_delay + required_delta;
				for (int i = current_idx - 1; i >= 0; --i) {
					double d = get_lib_delay(sorted_buffer_libs[i], fanout);
					best_idx = i;
					if (d >= target_delay) break;
				}
				double max_available_delay = get_lib_delay(sorted_buffer_libs[0], fanout);
				if (max_available_delay < target_delay) {
					best_idx = 0;
					deficit = target_delay - max_available_delay;
				}
			}
			else {
				// 需要變快
				target_delay = current_delay - required_delta;
				if (target_delay < 0) target_delay = 0.0;
				for (int i = current_idx + 1; i < sorted_buffer_libs.size(); ++i) {
					double d = get_lib_delay(sorted_buffer_libs[i], fanout);
					best_idx = i;
					if (d <= target_delay) break;
				}
				double min_available_delay = get_lib_delay(sorted_buffer_libs.back(), fanout);
				if (min_available_delay > target_delay) {
					best_idx = sorted_buffer_libs.size() - 1;
				}
			}

			// 執行 Sizing 與局部更新
			if (best_idx != current_idx) {
				cout << "[Sizing] " << node->name << " | 替換: " << sorted_buffer_libs[current_idx].name << " -> " << sorted_buffer_libs[best_idx].name << "\n";
				node->type = sorted_buffer_libs[best_idx].type;
				resize_count++;
				update_tree_delays(node);
			}
			else if (deficit <= 1e-5) {
				cout << "[跳過] Buffer " << node->name << " 已達物理極限。\n";
				skip_count++;
			}
		}
		// ========================================================
		// 3. 處理 FF 特例 (無法 Sizing，全權交給 Insertion)
		// ========================================================
		else if (node->type == 0) {
			if (abs(up_weight) <= 1e-5) {
				deficit = required_delta; // 直接把缺口轉交給 Insertion
				isolation_count++;
				cout << "[隔離準備] FF " << node->name << " 無法 Sizing，將直接啟動 Insertion 彌補 " << deficit << " Delay。\n";
			}
			else {
				cout << "[跳過] FF " << node->name << " 無法加速，留待下輪。\n";
				skip_count++;
				continue; // FF 且需要變快，無能為力，直接換下一個節點
			}
		}

		// ========================================================
		// 4. Insertion 執行 (統一處理 Buffer 缺口與 FF 隔離)
		// ========================================================
		if (deficit > 1e-5) {
			Node* original_parent = node->CTparent;
			Node* current_child = node;

			// 斷開連結
			auto it = find(original_parent->CTchildren.begin(), original_parent->CTchildren.end(), node);
			if (it != original_parent->CTchildren.end()) {
				original_parent->CTchildren.erase(it);
			}

			double added_delay = 0.0;
			int inserted_nodes_for_this_target = 0;

			// 串聯新 Buffer
			while (added_delay < deficit) {
				Node* new_buf = new Node();
				new_buf->name = "NEW_BUF_" + to_string(new_buf_counter++);
				new_buf->type = 1;

				new_buf->CTchildren.push_back(current_child);
				current_child->CTparent = new_buf;
				node_map[new_buf->name] = new_buf;

				double delay_provided = get_lib_delay(sorted_buffer_libs[0], 1);
				added_delay += delay_provided;

				current_child = new_buf;
				inserted_nodes_for_this_target++;
				insert_count++;
			}

			// 接回 Parent
			original_parent->CTchildren.push_back(current_child);
			current_child->CTparent = original_parent;

			cout << "[Insertion] 成功在 " << node->name << " 上方串接 " << inserted_nodes_for_this_target << " 顆新 Buffer。\n";

			// 局部更新
			update_tree_delays(current_child);
		}
	}

	cout << "--- 修復結算 ---\n";
	cout << "Sizing: " << resize_count << " 次 | FF 隔離: " << isolation_count << " 次 | Insertion: " << insert_count << " 顆 | 跳過: " << skip_count << " 次\n\n";
}

void exportModifiedClockTree(const string& output_filename) {
	ofstream outFile(output_filename);

	if (!outFile.is_open()) {
		cerr << "[Error] 無法開啟檔案: " << output_filename << "\n";
		return;
	}

	if (root_node == nullptr) {
		cerr << "[Error] root_node 為空，無法輸出電路結構。\n";
		return;
	}

	// 定義一個內部的遞迴 Lambda 函式來處理寫入邏輯
	// 使用 auto& self 來允許 Lambda 呼叫自身
	auto writeClockTreeRecursive = [&](auto& self, Node* node, int depth) -> void {
		if (node == nullptr) return;

		if (node->type == -1) { // ROOT_CLOCK
			outFile << "Root: " << node->name << "\n";
		}
		else {
			// 處理非 Root 節點：加入對應的縮排 (每層 4 個空白)
			string indent(depth * 4, ' ');
			outFile << indent << "[" << depth << "] " << node->name << " ";

			if (node->type == 0) { // FLIP_FLOP
				outFile << "(FIFO) (SINK)\n";
			}
			else if (node->type > 0) {
				// 處理 Buffer：直接透過 type - 1 作為 index 取得名稱，時間複雜度 O(1)
				string bufferName = "UNKNOWN_BUFFER";
				if (node->type > 0 && node->type <= sorted_buffer_libs.size()) {
					bufferName = sorted_buffer_libs[node->type - 1].name;
				}
				outFile << "(" << bufferName << ")\n";
			}
		}

		// 遞迴處理所有子節點，深度 + 1
		for (Node* child : node->CTchildren) {
			self(self, child, depth + 1);
		}
	};

	// 從 root 開始啟動遞迴，初始深度為 0
	writeClockTreeRecursive(writeClockTreeRecursive, root_node, 0);

	outFile.close();
	cout << "[Info] 成功輸出 Clock Tree 結構至 " << output_filename << "\n";
}


int main() {
	SetConsoleOutputCP(CP_UTF8);

	//關閉 I/O 同步，極限提升讀檔速度
	ios_base::sync_with_stdio(false);
	cin.tie(NULL);

	//呼叫函式，傳入你的 lib 檔名與 map
	read_delay_rpt("SS_delay.rpt", true);
	read_delay_rpt("FF_delay.rpt", false);

	parse_buffer_library("buf.lib");

	parse_clock_tree("clk_tree.structure");


	// --- 進入迴圈前 ---
	// 程式剛讀完檔，整棵樹都還沒算過，所以「初始全域計算」保留在迴圈外面
	if (root_node != nullptr) {
		update_tree_delays(root_node);
	}

	int iteration = 1;
	int max_iterations = 20;

	while (iteration <= max_iterations) {
		cout << "\n=== 第 " << iteration << " 輪 ===\n";

		// 這裡原本的 update_tree_delays(root_node, 0.0f, 0.0f); 直接刪除！
		// 因為在前一輪的 resize_selected_buffers 裡面已經局部更新好了！

		// 1. 重算 Data Path 的 Slack (因為 Delay 變了，Skew 變了，Slack 也要跟著變)
		calculate_data_path_slack();

		// 2. 清空舊圖並重建 Constraint Graph
		clear_constraint_graph();
		build_constraint_graph();

		// 3. 找負環
		find_negative_cycles();

		if (negative_cycles.empty()) break; // 收斂成功！

		// 4. 選節點並執行 Sizing / Insertion (這裡面會自動做局部 Delay 更新！)
		select_minimum_upward_nodes();
		resize_selected_buffers();

		iteration++;
	}
	exportModifiedClockTree("modified_clk_tree.structure");
	return 0;
}