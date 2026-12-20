"""同期(TC)ケーブル配線の自動計画(分配器カスケード・在庫共有・フロア別グループ対応)。

power.py/lan.py との違い(詳細は SYNC_WIRING_DESIGN.md 参照):
  - カメラは3グループ(フロア)に分かれ、各グループは「Lockit(TC発生器) -> 共有の0段目分配器
    -> グループ専用の1段目 -> 2段目 -> ... -> カメラ」という分配器のカスケードで配線する。
  - ①同一グループ内の全カメラは、通過する段数・各段の分配器モデル(＝分配数)・各区間の
    ケーブル規格長まで完全に同一でなければならない(等長配線)。グループが違えば構造・長さは
    異なってよい。
  - ②分配器・ケーブルは3グループで共有の有限在庫(splitter_inventory/cable_inventory)。
  - ③在庫の「本数」が尽きた場合はエラーにせず、在庫を超えて機材を使う(追加購入の前提)。
     超過した機材・本数は inventory_overage として返す(呼び出し側で画面表示する)。
  - ④各区間のケーブル長は power.py/lan.py と同じく壁沿いの実距離(+引き込み線)で決める。
     ただし「等長配線」のため、1区間につき1つの規格長をグループ全体で共有する(個々の
     実距離がその規格長より短ければ、現場で余りを巻いて収める=規格長 >= 実距離 でよい)。
     そのため、各区間では「その区間に属する全ケーブルの実距離の最大値」以上の最小の規格長を
     選ぶ。在庫のどの規格長もその最大値に届かない場合(本数の問題ではなく、そもそも最長の
     規格でも長さが足りない場合)は、在庫にある最長の規格を使ったうえで「不足分(m)」を
     length_shortfall として記録する(①本数超過、②長さ不足、の2種類の超過がある)。
  - ⑤分配器は1ポートを上位(入力)に使うため、実際に下流へ振り分けられるのは ports-1 本
    (カスケードの途中段でも最終段でも同じ)。

処理の流れ(グループごと):
  1. 段数1..max_depthの全候補(分配器モデル列)について、容量(収容カメラ数)を満たすものを
     実際に組み立て(cluster_along_perimeter)、各区間の実距離の最大値を求める。その上で、
     ①長さ不足が無い、②共有在庫内に収まる、③総台数が少ない、④無駄に大きいモデルを使わない、
     の優先順で最良の候補を選ぶ(choose_stage_sequence)。1段で容量的に足りる場合でも、
     最終段を複数台に分けた方が実距離の最大値が縮むならそちらを優先する(1段構成に妥協しない)。
  1b. 段数(=combo)を決めた後、さらに最終段の台数だけを容量の限界まで増やせないか試す
     (refine_final_stage_count)。同じモデル・同じ段数のまま、最終段のcapを実効分配数より
     小さくして台数を増やし、各台の担当範囲を狭めることで実距離の最大値を縮められないか、
     1と同じ閾値つき貪欲法で検討する(例: 2F_RAILのES246×2台→3台)。
  2. 周長のカット点は power.py の far_corner(撮影対象から遠い角を避ける)ではなく、
     best_cut_s(実際のカメラの並びで一番大きい隙間)を使う(詳細はdocstring参照)。
  3. 各区間の実距離の最大値以上の最小の規格長を選ぶ(§④)。
  4. 3グループの1段目を、共有の0段目分配器(最小で3分配必要)にまとめる。0段目から各
     グループの1段目への配線は直線距離(特定の壁に属さないため)。
"""
import itertools
from collections import Counter

from power import project_to_rect, seg_point, seg_s, wall_path


def best_cut_s(raw_s_values, p):
    """周長座標(raw, [0,p)上の円環)の集合を見て、連続する2点間の隙間が最大になる区間の
    終点(=次の点の位置)をカット点として返す。そこで切れば、残りの点はその隙間をまたがず
    一直線に並ぶ。

    power.py の far_corner(撮影対象から最も遠い角を避ける)は、カメラが矩形の全周にほぼ
    均等に広がる前提では良いカット点になるが、sync.py の wiring_perimeter は細長い
    矩形(例: ステージ沿いの帯)でカメラが実質1辺にしか並ばないことがあり、その場合
    far_cornerが密集したカメラ列の途中にカット点を置いてしまい、一部のカメラだけ
    (本来は隣接しているのに)残り3辺を遠回りする経路になるバグがあった。そのため
    sync.pyでは、実際のカメラの並び方だけを見てカット点を選び直す。"""
    if not raw_s_values:
        return 0.0
    vals = sorted(v % p for v in raw_s_values)
    n = len(vals)
    best_gap, cut = -1.0, vals[0]
    for i in range(n):
        a, b = vals[i], vals[(i + 1) % n]
        gap = (b - a) % p
        if gap > best_gap:
            best_gap, cut = gap, b
    return cut


def effective_fanout(ports):
    """分配器の実効分配数(1ポートは上位からの入力に使うため ports-1)。"""
    return ports - 1


def capacity(fanouts):
    """各段の実効分配数のリストから、最終的に収容できるカメラ数(積)を返す。"""
    cap = 1
    for f in fanouts:
        cap *= f
    return cap


def devices_per_stage(fanouts, n_leaves):
    """各段の実効分配数から、段ごとに必要な分配器の台数を1段目から順に返す(末尾=カメラ側)。
    末尾から「上位は下位の台数をports-1でまとめた台数」を逆算していく。"""
    counts = [0] * len(fanouts)
    need = n_leaves
    for i in range(len(fanouts) - 1, -1, -1):
        need = -(-need // fanouts[i])  # ceil division
        counts[i] = need
    return counts


def balanced_chunk_sizes(n, cap):
    """n個を、台数(=ceil(n/cap), capは変えない)は変えずにできるだけ均等なサイズのチャンクに
    分けるときの各チャンクのサイズを返す(先頭からcap台ずつ機械的に切り出すと、割り切れない
    場合に最後のチャンクだけ少なくなり偏る。例: n=38,cap=23 なら台数ずつ切り出すと23台/15台に
    なるが、均等なら19台/19台にできる)。サイズの差は最大1。"""
    count = -(-n // cap)  # ceil division。台数そのものはcapの切り出しと変わらない
    base, extra = divmod(n, count)
    return [base + 1 if i < extra else base for i in range(count)]


def cluster_along_perimeter(items, xy_of, w, d, ox, oy, corner_s, cap, id_prefix):
    """items(各要素=下位の1台 or 1カメラ)を、フロアのwiring_perimeter上の周長座標でソートし、
    台数(=ceil(len(items)/cap))はcapで決めつつ、各チャンクのサイズは均等にして分ける
    (power.pyのgroup_by_distanceと違い、配線長の上限ではなく台数の上限でチャンク分けする。
    同期は等長配線のため、チャンクごとの長さ調整はせず、グループ全体での最大値を後段で
    ケーブル規格選びに使う)。

    戻り値: [{"id","xy","members":[item,...],"lengths":{item: length},"paths":{item: path}}, ...]
    """
    p = 2 * (w + d)
    proj, drop = {}, {}
    for it in items:
        x, y = xy_of(it)
        p_local, dist = project_to_rect(x - ox, y - oy, w, d)
        proj[it], drop[it] = p_local, dist

    def adjusted_s(it):
        px, py = proj[it]
        return (seg_s(px, py, w, d) - corner_s) % p

    items_sorted = sorted(items, key=adjusted_s)
    devices = []
    idx = 0
    for size in balanced_chunk_sizes(len(items_sorted), cap):
        chunk = items_sorted[idx:idx + size]
        idx += size
        s_vals = {it: adjusted_s(it) for it in chunk}
        s_mean = sum(s_vals.values()) / len(s_vals)
        dev_local = seg_point((corner_s + s_mean) % p, w, d)
        dev_xy = (dev_local[0] + ox, dev_local[1] + oy)
        lengths, paths = {}, {}
        for it in chunk:
            s = s_vals[it]
            lo, hi = (s, s_mean) if s <= s_mean else (s_mean, s)
            path_local = wall_path(lo, hi, corner_s, w, d)
            if s > s_mean:
                path_local = list(reversed(path_local))
            x, y = xy_of(it)
            paths[it] = [(x, y)] + [(px + ox, py + oy) for px, py in path_local]
            lengths[it] = abs(s_mean - s) + drop[it]
        devices.append({"id": f"{id_prefix}{len(devices) + 1:02d}", "xy": dev_xy,
                         "members": chunk, "lengths": lengths, "paths": paths})
    return devices


def build_stage_devices(combo, cam_ids, cam_xy, w, d, ox, oy, corner_s, floor_id, final_cap_override=None):
    """分配器モデル列(combo, 1段目→最終段)に沿って、カメラ側から1段目へ向けて
    cluster_along_perimeter を繰り返し適用し、各段の分配器(位置・配下・実距離)を求める。
    final_cap_override: 指定すると、最終段(カメラ側)だけモデルの実効分配数の代わりにこの値を
    cap として使う(モデルの容量に余裕があっても、あえて台数を増やして実距離を縮めたい場合に
    使う。choose_stage_sequenceのrefine_final_stage_count参照)。
    戻り値: stage_devices(combo と同じ並び、各要素は device のリスト)。1段目は必ず1台になる
    とは限らない(final_cap_overrideで台数を増やしすぎると、上位の段が収容しきれず1段目が
    複数台になることがある。呼び出し側でlen(leaves)==1を確認すること)。
    """
    xy_of = dict(cam_xy)
    leaves = list(cam_ids)
    stage_devices = [None] * len(combo)
    for stage_idx in range(len(combo) - 1, -1, -1):
        if stage_idx == len(combo) - 1 and final_cap_override is not None:
            cap = final_cap_override
        else:
            cap = effective_fanout(combo[stage_idx]["ports"])
        devices = cluster_along_perimeter(
            leaves, lambda it, m=xy_of: m[it], w, d, ox, oy, corner_s, cap,
            id_prefix=f"SYNC_{floor_id}_S{stage_idx + 1}_")
        stage_devices[stage_idx] = devices
        xy_of = {dev["id"]: dev["xy"] for dev in devices}
        leaves = [dev["id"] for dev in devices]
    return stage_devices, leaves


def edges_for(stage_devices):
    """stage_devicesから、各区間(段と段の間、最終段とカメラの間)の実距離の最大値と、
    その区間に必要なケーブル本数を求める。戻り値: [{"required_max_m","count"}, ...](1段目側から)。"""
    edges = []
    for devices in stage_devices:
        required_max = max(length for dev in devices for length in dev["lengths"].values())
        count = sum(len(dev["members"]) for dev in devices)
        edges.append({"required_max_m": required_max, "count": count})
    return edges


STAGE_DEPTH_IMPROVEMENT_THRESHOLD_M = 12.0
"""深さを1つ増やすのに必要な、実距離の最大値の最低改善量[m]。

容量的に浅い段数で足りてしまう場合でも、最終段を複数台に分ければ各台の担当範囲が狭まり
実距離の最大値が縮むことがある(例: 1Fは20台でES246単体(1段)で足りるが、66.4mになる)。
一方で「実距離が一番短い候補を無条件で選ぶ」と、全段を最小分配(DcodeTC)にする極端な多段
構成が選ばれ、在庫を大幅に超える非現実的な結果になることが判明した。そのため、深さを1つ
増やして改善する量がこの閾値未満になった時点で打ち切る貪欲法にする(SYNC_WIRING_DESIGN.md
§14⑤)。1F(20台)で検証(balanced_chunk_sizes導入後の数値。§14⑦参照): 1段(66.4m)→
2段のDcodeTC+ALICE×2台(43.7m、改善22.6m、採用)→3段(32.3m、改善11.4m)。この3段への
深追いを止めるため、閾値は11.4mより大きい必要がある。"""


def choose_stage_sequence(cam_ids, cam_xy, w, d, ox, oy, corner_s, floor_id,
                           model_catalog, splitter_remaining, max_cable_len, max_depth=6):
    """n=len(cam_ids)台を収容できる(容量>=n)分配器モデル列を選ぶ。

    深さ1から順に、その深さで達成できる最良の構成(実距離の最大値が最小のもの)を求め、
    1つ前に採用した深さの構成と比べて STAGE_DEPTH_IMPROVEMENT_THRESHOLD_M [m] 以上
    改善するなら採用して次の深さに進み、改善が閾値未満ならそこで打ち切る(詳細は
    STAGE_DEPTH_IMPROVEMENT_THRESHOLD_M のdocstring参照)。

    同じ深さの中でのタイブレークは、①実距離の最大値が小さいこと、②共有在庫
    (splitter_remaining)内の台数で収まること、③総台数が少ないこと、④各段のポート数の
    合計が小さいこと(無駄に大きいモデルを使わない)、の順。

    戻り値: (combo, stage_devices, within_inventory)。
    """
    n = len(cam_ids)
    accepted = None  # (sort_key, combo, stage_devices, within_inventory, max_required)
    for depth in range(1, max_depth + 1):
        depth_best = None
        for combo in itertools.product(model_catalog, repeat=depth):
            fanouts = [effective_fanout(m["ports"]) for m in combo]
            if capacity(fanouts) < n:
                continue
            stage_devices, top = build_stage_devices(list(combo), cam_ids, cam_xy, w, d, ox, oy, corner_s, floor_id)
            if len(top) != 1:
                continue  # 容量チェック済みのはずだが念のため
            edges = edges_for(stage_devices)
            max_required = max(e["required_max_m"] for e in edges)
            total = Counter()
            for m, devices in zip(combo, stage_devices):
                total[m["name"]] += len(devices)
            within_inventory = all(total[name] <= splitter_remaining.get(name, 0) for name in total)
            sort_key = (round(max_required, 3), 0 if within_inventory else 1,
                        sum(total.values()), sum(m["ports"] for m in combo))
            if depth_best is None or sort_key < depth_best[0]:
                depth_best = (sort_key, list(combo), stage_devices, within_inventory, max_required)
        if depth_best is None:
            continue  # この深さではまだ容量を満たせない
        if accepted is None or accepted[4] - depth_best[4] >= STAGE_DEPTH_IMPROVEMENT_THRESHOLD_M:
            accepted = depth_best
        else:
            break  # 改善が閾値未満になったので、これ以上深くしない
    if accepted is None:
        raise ValueError(f"{floor_id}: {n}台を収容できる分配器モデル列が max_depth={max_depth} 以内に"
                          "見つかりません(モデルカタログを見直してください)。")
    _sort_key, combo, stage_devices, _within_inventory, max_required = accepted

    stage_devices, _max_required = refine_final_stage_count(
        combo, stage_devices, cam_ids, cam_xy, w, d, ox, oy, corner_s, floor_id, max_required)

    total = Counter()
    for m, devices in zip(combo, stage_devices):
        total[m["name"]] += len(devices)
    within_inventory = all(total[name] <= splitter_remaining.get(name, 0) for name in total)
    return combo, stage_devices, within_inventory


def refine_final_stage_count(combo, stage_devices, cam_ids, cam_xy, w, d, ox, oy, corner_s, floor_id,
                              max_required):
    """choose_stage_sequenceが段数(深さ)を決めた後、段数・モデル列(combo)は固定したまま、
    最終段(カメラ側)の台数だけをさらに増やせないか試す。

    choose_stage_sequenceの深さ探索は、各段のcapに常にモデルの実効分配数(effective_fanout)を
    使うため、容量に余裕があっても台数は増やさない(例: 2F_RAILのES246×2台はceil(38/23)=2台と
    いう「容量が満たせる最小台数」であり、「ES246をもう1台足して3台にし、各台の担当範囲を
    狭めて実距離を縮める」という選択肢は、段数を変える探索には含まれていない)。

    ここでは build_stage_devices の final_cap_override を使い、最終段のcapを実効分配数より
    小さくして台数だけを増やしながら(cap_overrideをnatural_cap-1から1まで1ずつ減らす)、
    STAGE_DEPTH_IMPROVEMENT_THRESHOLD_M と同じ閾値つき貪欲法で改善を試す。capを減らしても
    実際の台数(チャンク数)が変わらないケースはスキップし、変わった時点で初めて候補として
    評価する。上位段(combo[:-1])のcapは変えないため、最終段の台数を増やしすぎると上位段が
    収容しきれなくなることがある(build_stage_devicesの戻り値topが1台にならない)。その場合は
    そこで打ち切る(段数自体を増やす判断はchoose_stage_sequence側の役割であり、ここでは行わない)。

    戻り値: (stage_devices, max_required)。改善できなければ引数をそのまま返す。
    """
    natural_cap = effective_fanout(combo[-1]["ports"])
    best_devices, best_required = stage_devices, max_required
    prev_count = len(stage_devices[-1])
    for cap_override in range(natural_cap - 1, 0, -1):
        candidate_devices, top = build_stage_devices(
            combo, cam_ids, cam_xy, w, d, ox, oy, corner_s, floor_id, final_cap_override=cap_override)
        if len(candidate_devices[-1]) == prev_count:
            continue  # 台数が変わらない(=結果が変わらない)ので評価不要
        if len(top) != 1:
            break  # 上位段が収容しきれなくなった
        candidate_required = max(e["required_max_m"] for e in edges_for(candidate_devices))
        if best_required - candidate_required >= STAGE_DEPTH_IMPROVEMENT_THRESHOLD_M:
            best_devices, best_required = candidate_devices, candidate_required
            prev_count = len(candidate_devices[-1])
        else:
            break  # 改善が閾値未満になったので、これ以上台数を増やさない
    return best_devices, best_required


def choose_cable(required_m, cable_inventory):
    """required_m以上の最小の規格長を選ぶ(①在庫本数が尽きていれば、在庫を無視してその規格長を
    選び、over=Trueを返す)。②在庫にある最長の規格でも required_m に届かない場合は、最長の規格を
    使ったうえで、不足分(m)を length_shortfall として返す(0なら不足なし)。
    cable_inventory: [{"length_m","remaining"}, ...] (昇順、remaining=Noneは無制限)。"""
    for entry in cable_inventory:
        if entry["length_m"] >= required_m and (entry["remaining"] is None or entry["remaining"] > 0):
            return entry, False, 0.0
    for entry in cable_inventory:
        if entry["length_m"] >= required_m:
            return entry, True, 0.0
    longest = cable_inventory[-1]
    return longest, longest["remaining"] is not None and longest["remaining"] <= 0, required_m - longest["length_m"]


def use_cable(entry, count, usage, overage):
    """在庫(entry["remaining"])を消費する。超過分は「このcallの直前に実際に残っていた分
    (0未満にはならない)」を基準に計算する。一度在庫が尽きた(remainingが0未満になった)後の
    呼び出しで remaining をそのまま使うと、マイナス分がさらにマイナスされて超過数が
    何倍にも水増しされてしまうため、available=max(0, remaining) を基準にする。"""
    usage[entry["length_m"]] = usage.get(entry["length_m"], 0) + count
    if entry["remaining"] is not None:
        available = max(0, entry["remaining"])
        over = max(0, count - available)
        entry["remaining"] -= count
        if over > 0:
            overage[entry["length_m"]] = overage.get(entry["length_m"], 0) + over


def use_splitter(name, count, remaining, usage, overage):
    """remaining: {name: 残り在庫数}。在庫を直接消費し(負になってもよい)、超過分をoverageに積む。
    use_cableと同じ理由で、超過は「直前に実際に残っていた分(0未満にはならない)」基準で計算する。"""
    usage[name] = usage.get(name, 0) + count
    available = max(0, remaining.get(name, 0))
    over = max(0, count - available)
    remaining[name] = remaining.get(name, 0) - count
    if over > 0:
        overage[name] = overage.get(name, 0) + over


def stage0_edge(floor_geom, floors, stage0_candidate_xy, host_floor, floor_id, target_xy):
    """STAGE0(host_floorの壁上)から、floor_idのルート(target_xy)までの経路を求める。
    同じフロアなら、host_floorの壁沿い経路だけでよい。別フロアの場合、STAGE0はhost_floor
    の壁にしか物理的に存在できないので、まずhost_floorの壁沿いに「target_xyの真下
    (同じx,y)」まで行き、そこから床の高さ分(floor_idのheight)だけ立ち上がり配線を
    追加する、という2段構成にする(host_floorの壁からtarget_xyへの垂直方向の飛び降り/
    斜め区間は作らない)。
    floor_geom: {floor_id: (w,d,ox,oy,corner_s)}。floors: {floor_id: {"height":, ...}}。
    戻り値: (required_m, path)。pathはSTAGE0の実位置から始まるworld座標のリスト。
    """
    w, d, ox, oy, corner_s = floor_geom[host_floor]
    p = 2 * (w + d)
    s0_local, drop0 = project_to_rect(stage0_candidate_xy[0] - ox, stage0_candidate_xy[1] - oy, w, d)
    s_t_local, drop_t = project_to_rect(target_xy[0] - ox, target_xy[1] - oy, w, d)
    s0 = (seg_s(*s0_local, w, d) - corner_s) % p
    s_t = (seg_s(*s_t_local, w, d) - corner_s) % p
    lo, hi = (s0, s_t) if s0 <= s_t else (s_t, s0)
    path_local = wall_path(lo, hi, corner_s, w, d)
    if s0 > s_t:
        path_local = list(reversed(path_local))
    # wall_pathの終点はhost_floorの壁上でのtarget_xyの投影点(drop_t分だけtarget_xyから
    # ズレている)。host_floor自身の場合はdrop_t≈0(target_xyは元々host_floorの壁上に
    # あるため重複点になるだけで無害)だが、別フロアの場合はこの投影点がtarget_xyの実座標と
    # 一致しないため、最後にtarget_xy自身を足して引き込み線(drop)区間を描画に反映する。
    path = [stage0_candidate_xy] + [(px + ox, py + oy) for px, py in path_local] + [target_xy]
    height_extra = 0.0 if floor_id == host_floor else floors[floor_id]["height"]
    required = abs(s_t - s0) + drop0 + drop_t + height_extra
    return required, path


def place_stage0(floors, floor_geom, group_root_xy, model_catalog, splitter_remaining,
                  splitter_usage, splitter_overage, cable_inventory, cable_usage, cable_overage,
                  length_shortfall):
    """共有のSTAGE0(0段目分配器)を配置し、各フロアのルート(group_root_xy)までの配線を
    求める(stage0_edge参照)。在庫消費・超過・length_shortfallの記録は呼び出し側から
    渡された辞書/リストに直接積む(compute_sync_plan・sync_unequal.py双方から共有する
    ための抽出。Lockitは短いケーブルでSTAGE0のすぐ隣に同居するだけなので、別個には
    モデル化しない)。

    group_root_xy: {floor_id: xy}(各フロアでSTAGE0に直結する最上位ノードの座標)。

    戻り値: (stage0_info, per_floor_edge)。
      stage0_info: {"name","ports","xy","floor"}
      per_floor_edge: {floor_id: edge_dict}(edge_dictは"from":"stage0","to":"stage1"の
                       辞書。呼び出し側で各グループのedgesリストの先頭にinsertする)。
    """
    n_groups = len(group_root_xy)
    stage0_model = None
    for m in sorted(model_catalog, key=lambda m: m["ports"]):
        if effective_fanout(m["ports"]) >= n_groups and splitter_remaining.get(m["name"], 0) > 0:
            stage0_model = m
            break
    if stage0_model is None:
        stage0_model = min((m for m in model_catalog if effective_fanout(m["ports"]) >= n_groups),
                            key=lambda m: m["ports"])
    use_splitter(stage0_model["name"], 1, splitter_remaining, splitter_usage, splitter_overage)

    # STAGE0はどこか1グループの壁際に置く(浮いた位置には置けない)。3グループのルートの
    # 重心を仮の目安にしつつ、各フロアの壁に実際に載せた場合の「全配線のうち最大の実距離」
    # を比較し、一番短く収まるフロアの壁上の点を採用する。
    centroid = (sum(xy[0] for xy in group_root_xy.values()) / n_groups,
                sum(xy[1] for xy in group_root_xy.values()) / n_groups)

    best_host, best_xy, best_cost = None, None, None
    for host_floor in group_root_xy:
        w, d, ox, oy, _corner_s = floor_geom[host_floor]
        proj, _drop = project_to_rect(centroid[0] - ox, centroid[1] - oy, w, d)
        candidate_xy = (proj[0] + ox, proj[1] + oy)
        cost = max(stage0_edge(floor_geom, floors, candidate_xy, host_floor, fid, xy1)[0]
                   for fid, xy1 in group_root_xy.items())
        if best_cost is None or cost < best_cost:
            best_host, best_xy, best_cost = host_floor, candidate_xy, cost
    stage0_xy = best_xy

    per_floor_edge = {}
    for floor_id, xy in group_root_xy.items():
        required, path = stage0_edge(floor_geom, floors, stage0_xy, best_host, floor_id, xy)
        entry, over, shortfall = choose_cable(required, cable_inventory)
        use_cable(entry, 1, cable_usage, cable_overage)
        per_floor_edge[floor_id] = {
            "from": "stage0", "to": "stage1", "cable_len_m": entry["length_m"],
            "required_max_m": required, "count": 1, "over_inventory": over, "length_shortfall_m": shortfall,
            "path": path,
        }
        if shortfall > 0:
            length_shortfall.append({"group": floor_id, "from": "stage0", "to": "stage1",
                                     "required_m": required, "longest_available_m": entry["length_m"],
                                     "shortfall_m": shortfall})

    stage0_info = {"name": stage0_model["name"], "ports": stage0_model["ports"], "xy": stage0_xy,
                    "floor": best_host}
    return stage0_info, per_floor_edge


def compute_sync_plan(floors, cam_defs, sync_constraints, max_depth=6):
    """floors: {floor_id: {"wiring_perimeter": {...}}}(順序保持、=同期グループ)。
    cam_defs: {camera_id: {"x","y","floor",...}}。target_xyは不要(sync.pyのカット点は
    撮影対象ではなくカメラの並び自体から決めるため、power.py/lan.pyと違いtarget_xyを使わない)。
    sync_constraints: {"splitter_inventory":[{"name","ports","count"}],
                       "cable_inventory":[{"length_m","count"(Noneで無制限)}]}。

    戻り値: {
      "stage0": {"name","ports","xy","floor"}。xyは"floor"のwiring_perimeter壁上の点
                (STAGE0は浮いた位置には置けないため、3グループのうちいずれかのフロアの壁に
                実際に載せる。どのフロアに載せるかは、3本の配線(各グループのstage0->stage1)
                のうち最大実距離が最小になるものを自動選択する。Lockitは短いケーブルで
                STAGE0のすぐ隣に同居するだけなので別個にはモデル化しない)。
      "groups": {floor_id: {
          "stage_sequence": [{"name","ports"}, ...],   # 1段目..最終段
          "stage_devices": [[device,...], ...],         # 同順。deviceは id/xy/members/lengths/paths
          "edges": [{"from","to","cable_len_m","required_max_m","count",
                     "over_inventory","length_shortfall_m"}, ...]。edges[0](stage0->stage1)は
                     他フロアの場合、STAGE0のあるフロアの壁沿い経路+そのフロアのheight分を
                     含む(詳細はstage0_edgeのdocstring参照)。
          "corner_xy": (x,y),
      }},
      "inventory_usage": {"splitters": {name:count}, "cables": {length_m:count}},
      "inventory_overage": {"splitters": {name:over}, "cables": {length_m:over}},
      "length_shortfall": [{"group","from","to","required_m","longest_available_m","shortfall_m"}, ...],
      "max_cable_len_m": 在庫カタログに存在する最長のケーブル規格長 [m],
    }
    """
    model_catalog = sorted(
        [{"name": e["name"], "ports": e["ports"]} for e in sync_constraints["splitter_inventory"]],
        key=lambda m: -m["ports"])
    splitter_remaining = {e["name"]: e["count"] for e in sync_constraints["splitter_inventory"]}
    cable_inventory = sorted(
        [{"length_m": e["length_m"], "remaining": e["count"]} for e in sync_constraints["cable_inventory"]],
        key=lambda e: e["length_m"])
    max_cable_len = max(e["length_m"] for e in cable_inventory)

    splitter_usage, splitter_overage = {}, {}
    cable_usage, cable_overage = {}, {}
    length_shortfall = []

    # カメラ数が多いグループから処理する(共有在庫を、制約が厳しい側から優先的に確保する)。
    group_order = sorted(floors.keys(),
                          key=lambda fid: -len([c for c in cam_defs.values() if c["floor"] == fid]))

    groups_result = {}
    group_stage1_xy = {}
    floor_geom = {}  # floor_id -> (w,d,ox,oy,corner_s)。0段目からの配線を壁沿いにするため後で使う。
    for floor_id in group_order:
        finfo = floors[floor_id]
        wp = finfo["wiring_perimeter"]
        w, d, ox, oy = wp["width"], wp["depth"], wp["x"], wp["y"]
        p = 2 * (w + d)

        cam_ids = [cid for cid, c in cam_defs.items() if c["floor"] == floor_id]
        if not cam_ids:
            continue
        cam_xy = {cid: (cam_defs[cid]["x"], cam_defs[cid]["y"]) for cid in cam_ids}

        # カット点(corner_s)は、撮影対象から遠い角(far_corner)ではなく、実際のカメラの
        # 並びの中で一番大きな隙間を選ぶ(sync.pyは経路がどこを通ってもよく、密集した
        # カメラ列の途中でカットされて遠回りになる方が問題のため)。
        raw_s_values = [seg_s(*project_to_rect(cam_xy[cid][0] - ox, cam_xy[cid][1] - oy, w, d)[0], w, d)
                         for cid in cam_ids]
        corner_s = best_cut_s(raw_s_values, p)
        floor_geom[floor_id] = (w, d, ox, oy, corner_s)

        combo, stage_devices, _within = choose_stage_sequence(
            cam_ids, cam_xy, w, d, ox, oy, corner_s, floor_id,
            model_catalog, splitter_remaining, max_cable_len, max_depth)
        group_stage1_xy[floor_id] = stage_devices[0][0]["xy"]

        # 分配器の在庫消費(モデルごとに段をまたいで合算)。
        model_counts = Counter()
        for model, devices in zip(combo, stage_devices):
            model_counts[model["name"]] += len(devices)
        for name, count in model_counts.items():
            use_splitter(name, count, splitter_remaining, splitter_usage, splitter_overage)

        # 区間ごとの必要配線長(そのグループ全体での最大値)とケーブル規格の選定。
        edges = []
        for stage_idx, devices in enumerate(stage_devices):
            required_max = max(length for dev in devices for length in dev["lengths"].values())
            total_count = sum(len(dev["members"]) for dev in devices)
            entry, over, shortfall = choose_cable(required_max, cable_inventory)
            use_cable(entry, total_count, cable_usage, cable_overage)
            from_label, to_label = f"stage{stage_idx + 1}", (
                "camera" if stage_idx == len(stage_devices) - 1 else f"stage{stage_idx + 2}")
            edges.append({"from": from_label, "to": to_label,
                          "cable_len_m": entry["length_m"], "required_max_m": required_max,
                          "count": total_count, "over_inventory": over, "length_shortfall_m": shortfall})
            if shortfall > 0:
                length_shortfall.append({"group": floor_id, "from": from_label, "to": to_label,
                                         "required_m": required_max, "longest_available_m": entry["length_m"],
                                         "shortfall_m": shortfall})

        cut_local = seg_point(corner_s, w, d)
        groups_result[floor_id] = {
            "stage_sequence": combo, "stage_devices": stage_devices, "edges": edges,
            "corner_xy": (cut_local[0] + ox, cut_local[1] + oy),
        }

    stage0_info, per_floor_edge = place_stage0(
        floors, floor_geom, group_stage1_xy, model_catalog, splitter_remaining,
        splitter_usage, splitter_overage, cable_inventory, cable_usage, cable_overage, length_shortfall)
    for floor_id, edge in per_floor_edge.items():
        groups_result[floor_id]["edges"].insert(0, edge)

    return {
        "stage0": stage0_info,
        "groups": groups_result,
        "inventory_usage": {"splitters": splitter_usage, "cables": cable_usage},
        "inventory_overage": {"splitters": splitter_overage, "cables": cable_overage},
        "length_shortfall": length_shortfall,
        "max_cable_len_m": max_cable_len,
    }
