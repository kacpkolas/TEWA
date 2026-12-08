"""Moduł oceny zagrożenia i parametrów zbliżenia (TEWA) w płaskim układzie 2D (x, y).

Implementuje:
- CPA / DCPA (d_dCPA, d_CPA),
- TCPA z obsługą obiektu chronionego nieruchomego (Wariant 1) oraz ruchomego (Wariant 2)
  wraz z interpretacją znaku i przypadkiem ||v_r|| == 0,
- CPAIUOT (CPA in Units of Time),
- TBH (Time Before Hit) dla DA nieruchomego oraz ruchomego (łamana CPA_1 - CPA_2),
- Normalizację Score_CPA i Score_TBH do przedziału [0, 1],
- Rozszerzalną architekturę (ThreatModel / TrajectoryPredictor) przygotowaną pod cele
  manewrujące (COS/ROT) i asynchroniczne dane (up-CPA -> p-CPA cubic spline -> złoty podział).
"""

from __future__ import annotations

from abc import ABC, abstractmethod
from dataclasses import dataclass
import math
from typing import Callable, Literal, Optional, Sequence

EPS = 1e-9
GOLDEN_RATIO_INV = (math.sqrt(5.0) - 1.0) / 2.0  # ~0.6180339887498949

Vec2 = tuple[float, float]
TcpaStatus = Literal["APPROACHING", "PAST_CPA", "AT_CPA", "NO_RELATIVE_MOTION"]


def _vec_sub(a: Vec2, b: Vec2) -> Vec2:
    return (a[0] - b[0], a[1] - b[1])


def _vec_add(a: Vec2, b: Vec2) -> Vec2:
    return (a[0] + b[0], a[1] + b[1])


def _vec_scale(v: Vec2, s: float) -> Vec2:
    return (v[0] * s, v[1] * s)


def _vec_dot(a: Vec2, b: Vec2) -> float:
    return a[0] * b[0] + a[1] * b[1]


def _vec_norm(v: Vec2) -> float:
    return math.hypot(v[0], v[1])


def _clamp01(value: float) -> float:
    if not math.isfinite(value):
        return 0.0
    if value < 0.0:
        return 0.0
    if value > 1.0:
        return 1.0
    return value


def _interpret_tcpa(status: TcpaStatus) -> str:
    if status == "NO_RELATIVE_MOTION":
        return "Brak ruchu względnego (||v_r|| == 0)"
    if status == "AT_CPA":
        return "Obiekty znajdują się w punkcie największego zbliżenia (TCPA == 0)"
    if status == "APPROACHING":
        return "TCPA > 0: obiekty zbliżają się do punktu największego zbliżenia w przyszłości"
    return "TCPA < 0: punkt CPA został już minięty lub obiekty się od siebie oddalają"


@dataclass(frozen=True)
class ObjectState:
    """Stan obiektu w płaskim układzie kartezjańskim 2D (x, y) oraz opcjonalne parametry manewru.

    Konwencja kursów (COG / ROT) w układzie ENU:
        - cog_rad = 0 oznacza kierunek północny (+Y), pi/2 kierunek wschodni (+X),
        - rot_rad_s > 0 oznacza zwrot zgodnie z ruchem wskazówek zegara.
    """

    position: Vec2
    velocity: Vec2 = (0.0, 0.0)
    timestamp: float = 0.0
    # Parametry opcjonalne dla modeli krzywoliniowych (np. AIS: SOG, COG, COS, ROT)
    sog: Optional[float] = None
    cog_rad: Optional[float] = None
    cos: float = 0.0        # Change Of Speed [m/s^2]
    rot_rad_s: float = 0.0  # Rate Of Turn [rad/s] (w układzie ENU zgodnie z ruchem wskazówek)

    def resolved_sog_cog(self) -> tuple[float, float]:
        """Zwraca (SOG, COG_rad) w konwencji ENU (0 = +Y/North, pi/2 = +X/East)."""
        if self.sog is not None and self.sog < 0.0:
            raise ValueError("sog nie może być ujemne")
        vel_norm = _vec_norm(self.velocity)
        sog = self.sog if self.sog is not None else vel_norm
        if self.cog_rad is not None:
            cog = self.cog_rad
        elif vel_norm > EPS:
            cog = math.atan2(self.velocity[0], self.velocity[1])
        else:
            cog = 0.0
        return sog, cog

    def resolved_velocity(self) -> Vec2:
        """Zwraca wektor prędkości (vx, vy), spójny zarówno z velocity, jak i z sog/cog_rad."""
        if self.sog is not None or self.cog_rad is not None:
            sog, cog = self.resolved_sog_cog()
            return (sog * math.sin(cog), sog * math.cos(cog))
        return self.velocity


@dataclass(frozen=True)
class TrajectoryPoint:
    """Punkt trajektorii predykowanej w czasie t."""

    t: float
    x: float
    y: float
    vx: float = 0.0
    vy: float = 0.0


@dataclass(frozen=True)
class CPAMetrics:
    """Wynik obliczeń parametrów zbliżenia CPA/DCPA, TCPA, CPAIUOT oraz TBH."""

    variant: Literal["stationary_da", "moving_da", "curvilinear"]
    cpa: Vec2                  # Pozycja CPA celu (CPA_2)
    cpa_da: Vec2               # Pozycja CPA obiektu chronionego (CPA_1; dla nieruchomego == p_o)
    dcpa: float                # d_dCPA / D_CPA: minimalna odległość w punkcie CPA [m]
    d_cpa: float               # Odległość od obecnej pozycji celu p_t do punktu CPA [m]
    tcpa: float                # Czas do punktu CPA [s] (>0 zbliżanie, <0 minięty/oddalanie)
    tcpa_status: TcpaStatus
    tcpa_interpretation: str
    cpaiuot: float             # CPAIUOT = d_dCPA / v [s]
    tbh: float                 # TBH - Szacowany Czas do Uderzenia [s]
    d_1: float = 0.0           # Odcinek p_o -> CPA_1 [m]
    d_2: float = 0.0           # Odcinek CPA_1 -> CPA_2 (= DCPA) [m]
    d_3: float = 0.0           # Odcinek p_t -> CPA_2 (= d_CPA) [m]


@dataclass(frozen=True)
class ThreatScore:
    """Znormalizowane oceny zagrożenia w przedziale [0, 1]."""

    score_cpa: float
    score_tbh: float
    combined_score: float


@dataclass(frozen=True)
class ThreatAssessmentResult:
    """Pełny wynik oceny zagrożenia wybranym modelem."""

    metrics: CPAMetrics
    scores: ThreatScore
    model_name: str


def normalize_threat_scores(
    dcpa: float,
    tbh: float,
    c_max: float,
    tbh_max: float,
    tcpa: Optional[float] = None,
    tcpa_status: Optional[TcpaStatus] = None,
    w_cpa: float = 0.5,
    w_tbh: float = 0.5,
) -> ThreatScore:
    """Normalizuje D_CPA (dcpa) oraz TBH do skali [0, 1] (1 = najwyższe zagrożenie, 0 = brak).

    Wzory:
        Score_CPA = clip(1 - D_CPA / c_max, 0, 1)
        Score_TBH = clip(1 - TBH / TBH_max, 0, 1)

    Jeśli przekazano tcpa < 0 (punkt CPA minięty / oddalanie się) lub brak ruchu
    względnego przy D_CPA > 0, brak bezpośredniego ryzyka kolizji w przyszłości -> 0.0.
    """
    if not math.isfinite(c_max) or c_max <= 0.0:
        raise ValueError("c_max musi być skończoną liczbą większą od 0")
    if not math.isfinite(tbh_max) or tbh_max <= 0.0:
        raise ValueError("tbh_max musi być skończoną liczbą większą od 0")
    if w_cpa < 0.0 or w_tbh < 0.0 or (w_cpa + w_tbh) <= 0.0:
        raise ValueError("Wagi w_cpa i w_tbh muszą być nieujemne, a ich suma > 0")

    if tcpa is not None and math.isnan(tcpa):
        return ThreatScore(score_cpa=0.0, score_tbh=0.0, combined_score=0.0)

    if tcpa_status == "PAST_CPA" or (tcpa is not None and tcpa < -EPS):
        return ThreatScore(score_cpa=0.0, score_tbh=0.0, combined_score=0.0)

    if not math.isfinite(dcpa):
        return ThreatScore(score_cpa=0.0, score_tbh=0.0, combined_score=0.0)

    if tcpa_status == "NO_RELATIVE_MOTION" and dcpa > EPS:
        return ThreatScore(score_cpa=0.0, score_tbh=0.0, combined_score=0.0)

    score_cpa = _clamp01(1.0 - (dcpa / c_max))
    if not math.isfinite(tbh) or tbh < 0.0:
        score_tbh = 0.0
    else:
        score_tbh = _clamp01(1.0 - (tbh / tbh_max))

    combined = (w_cpa * score_cpa + w_tbh * score_tbh) / (w_cpa + w_tbh)
    return ThreatScore(score_cpa=score_cpa, score_tbh=score_tbh, combined_score=combined)


class ThreatModel(ABC):
    """Bazowy interfejs strategii obliczeniowej dla oceny zagrożenia TEWA."""

    @property
    @abstractmethod
    def name(self) -> str:
        """Nazwa modelu."""

    @abstractmethod
    def compute_metrics(self, da: ObjectState, target: ObjectState) -> CPAMetrics:
        """Wylicza parametry CPA/DCPA, TCPA, CPAIUOT i TBH."""

    def evaluate(
        self,
        da: ObjectState,
        target: ObjectState,
        c_max: float = 10000.0,
        tbh_max: float = 120.0,
        w_cpa: float = 0.5,
        w_tbh: float = 0.5,
    ) -> ThreatAssessmentResult:
        """Wylicza metryki zbliżenia oraz znormalizowane oceny zagrożenia [0, 1]."""
        metrics = self.compute_metrics(da, target)
        scores = normalize_threat_scores(
            dcpa=metrics.dcpa,
            tbh=metrics.tbh,
            c_max=c_max,
            tbh_max=tbh_max,
            tcpa=metrics.tcpa,
            tcpa_status=metrics.tcpa_status,
            w_cpa=w_cpa,
            w_tbh=w_tbh,
        )
        return ThreatAssessmentResult(metrics=metrics, scores=scores, model_name=self.name)


class LinearThreatModel(ThreatModel):
    """Model liniowy zakładający ruch prostoliniowy jednostajny (Wariant 1 i Wariant 2)."""

    @property
    def name(self) -> str:
        return "LinearConstantVelocity"

    def compute_metrics(self, da: ObjectState, target: ObjectState) -> CPAMetrics:
        v_o = da.resolved_velocity()
        v_t = target.resolved_velocity()

        # Wyrównanie pozycji do wspólnego czasu t_ref dla danych asynchronicznych
        t_ref = max(da.timestamp, target.timestamp)
        p_o = _vec_add(da.position, _vec_scale(v_o, t_ref - da.timestamp))
        p_t = _vec_add(target.position, _vec_scale(v_t, t_ref - target.timestamp))

        v_o_scalar = _vec_norm(v_o)
        if v_o_scalar <= EPS:
            return self._compute_stationary_da(p_o, p_t, v_t)
        return self._compute_moving_da(p_o, v_o, v_o_scalar, p_t, v_t)

    def _compute_stationary_da(self, p_o: Vec2, p_t: Vec2, v_t: Vec2) -> CPAMetrics:
        v = _vec_norm(v_t)
        r = _vec_sub(p_t, p_o)
        if v <= EPS:
            dist = _vec_norm(r)
            cpaiuot = 0.0 if dist <= EPS else math.inf
            return CPAMetrics(
                variant="stationary_da",
                cpa=p_t,
                cpa_da=p_o,
                dcpa=dist,
                d_cpa=0.0,
                tcpa=0.0,
                tcpa_status="NO_RELATIVE_MOTION",
                tcpa_interpretation=_interpret_tcpa("NO_RELATIVE_MOTION"),
                cpaiuot=cpaiuot,
                tbh=0.0 if dist <= EPS else math.inf,
                d_1=0.0,
                d_2=dist,
                d_3=0.0,
            )

        # Rzut ortogonalny p_o na prostą p_t + t * v_t
        v_sq = _vec_dot(v_t, v_t)
        tcpa = -_vec_dot(r, v_t) / v_sq
        cpa = _vec_add(p_t, _vec_scale(v_t, tcpa))
        d_cpa = _vec_norm(_vec_sub(cpa, p_t))
        dcpa = _vec_norm(_vec_sub(cpa, p_o))

        if abs(tcpa) <= EPS:
            tcpa = 0.0
            status: TcpaStatus = "AT_CPA"
        elif tcpa > 0.0:
            status = "APPROACHING"
        else:
            status = "PAST_CPA"

        cpaiuot = (dcpa / v) if dcpa > EPS else 0.0
        # Dla zbliżania (tcpa >= 0): TCPA == d_CPA / v, więc TBH == (d_CPA + d_dCPA) / v
        tbh = (d_cpa + dcpa) / v if tcpa >= 0.0 else math.inf

        return CPAMetrics(
            variant="stationary_da",
            cpa=cpa,
            cpa_da=p_o,
            dcpa=dcpa,
            d_cpa=d_cpa,
            tcpa=tcpa,
            tcpa_status=status,
            tcpa_interpretation=_interpret_tcpa(status),
            cpaiuot=cpaiuot,
            tbh=tbh,
            d_1=0.0,
            d_2=dcpa,
            d_3=d_cpa,
        )

    def _compute_moving_da(
        self,
        p_o: Vec2,
        v_o: Vec2,
        v_o_scalar: float,
        p_t: Vec2,
        v_t: Vec2,
    ) -> CPAMetrics:
        r = _vec_sub(p_t, p_o)
        v_r = _vec_sub(v_t, v_o)
        v_r_sq = _vec_dot(v_r, v_r)
        v_t_scalar = _vec_norm(v_t)

        if v_r_sq <= EPS * EPS:
            dist = _vec_norm(r)
            cpaiuot = (dist / v_t_scalar) if (dist > EPS and v_t_scalar > EPS) else (0.0 if dist <= EPS else math.inf)
            return CPAMetrics(
                variant="moving_da",
                cpa=p_t,
                cpa_da=p_o,
                dcpa=dist,
                d_cpa=0.0,
                tcpa=0.0,
                tcpa_status="NO_RELATIVE_MOTION",
                tcpa_interpretation=_interpret_tcpa("NO_RELATIVE_MOTION"),
                cpaiuot=cpaiuot,
                tbh=0.0 if dist <= EPS else math.inf,
                d_1=0.0,
                d_2=dist,
                d_3=0.0,
            )

        tcpa = -_vec_dot(r, v_r) / v_r_sq
        dcpa = _vec_norm(_vec_add(r, _vec_scale(v_r, tcpa)))
        cpa_1 = _vec_add(p_o, _vec_scale(v_o, tcpa))
        cpa_2 = _vec_add(p_t, _vec_scale(v_t, tcpa))

        d_1 = _vec_norm(_vec_sub(cpa_1, p_o))
        d_2 = _vec_norm(_vec_sub(cpa_2, cpa_1))
        d_3 = _vec_norm(_vec_sub(cpa_2, p_t))

        if abs(tcpa) <= EPS:
            tcpa = 0.0
            status: TcpaStatus = "AT_CPA"
        elif tcpa > 0.0:
            status = "APPROACHING"
        else:
            status = "PAST_CPA"

        if dcpa <= EPS:
            cpaiuot = 0.0
        elif v_t_scalar > EPS:
            cpaiuot = dcpa / v_t_scalar
        else:
            cpaiuot = math.inf

        tbh = (d_1 + d_2 + d_3) / v_o_scalar if tcpa >= 0.0 else math.inf

        return CPAMetrics(
            variant="moving_da",
            cpa=cpa_2,
            cpa_da=cpa_1,
            dcpa=dcpa,
            d_cpa=d_3,
            tcpa=tcpa,
            tcpa_status=status,
            tcpa_interpretation=_interpret_tcpa(status),
            cpaiuot=cpaiuot,
            tbh=tbh,
            d_1=d_1,
            d_2=d_2,
            d_3=d_3,
        )


# ---------------------------------------------------------------------------
# Rozszerzenie dla celów manewrujących (COS / ROT) i danych asynchronicznych
# ---------------------------------------------------------------------------


class TrajectoryPredictor(ABC):
    """Interfejs predyktora trajektorii dla modeli krzywoliniowych."""

    @abstractmethod
    def predict(
        self,
        state: ObjectState,
        t_horizon: float,
        dt: float = 1.0,
    ) -> list[TrajectoryPoint]:
        """Generuje dyskretną trajektorię od state.timestamp do state.timestamp + t_horizon."""


class CurvilinearTrajectoryPredictor(TrajectoryPredictor):
    """Etap 1: Predykcja krzywoliniowa (SOG, COG, COS, ROT) przez całkowanie po czasie."""

    def predict(
        self,
        state: ObjectState,
        t_horizon: float,
        dt: float = 1.0,
    ) -> list[TrajectoryPoint]:
        if t_horizon < 0.0 or dt <= 0.0:
            raise ValueError("Wymagane t_horizon >= 0 oraz dt > 0")

        sog, cog = state.resolved_sog_cog()
        x, y = state.position
        t0 = state.timestamp
        vx0 = sog * math.sin(cog)
        vy0 = sog * math.cos(cog)
        pts = [TrajectoryPoint(t=t0, x=x, y=y, vx=vx0, vy=vy0)]

        if t_horizon <= EPS:
            return pts

        steps = max(1, int(math.ceil(t_horizon / dt)))
        step_dt = t_horizon / steps

        cur_sog = sog
        cur_cog = cog
        cur_vx, cur_vy = vx0, vy0

        for i in range(1, steps + 1):
            t_cur = t0 + i * step_dt
            next_sog = max(0.0, cur_sog + state.cos * step_dt)
            next_cog = cur_cog + state.rot_rad_s * step_dt
            next_vx = next_sog * math.sin(next_cog)
            next_vy = next_sog * math.cos(next_cog)

            # Całkowanie metodą trapezów
            x += 0.5 * (cur_vx + next_vx) * step_dt
            y += 0.5 * (cur_vy + next_vy) * step_dt

            cur_sog, cur_cog = next_sog, next_cog
            cur_vx, cur_vy = next_vx, next_vy
            pts.append(TrajectoryPoint(t=t_cur, x=x, y=y, vx=cur_vx, vy=cur_vy))

        return pts


def _fit_natural_cubic_spline(ts: Sequence[float], vs: Sequence[float]) -> Callable[[float], float]:
    """Buduje naturalny splajn kubiczny C^2 dla ściśle rosnących węzłów czasowych ts i wartości vs."""
    if len(ts) != len(vs):
        raise ValueError("Sekwencje ts i vs muszą mieć tę samą długość")

    n = len(ts)
    if n == 0:
        raise ValueError("Sekwencje ts i vs nie mogą być puste")
    if n == 1:
        val = vs[0]
        return lambda _t: val

    h = [ts[i + 1] - ts[i] for i in range(n - 1)]
    if any(step <= 0.0 for step in h):
        raise ValueError("Węzły czasowe ts muszą być ściśle rosnące (bez duplikatów)")

    if n == 2:
        t0, t1 = ts[0], ts[1]
        v0, v1 = vs[0], vs[1]
        slope = (v1 - v0) / (t1 - t0)
        return lambda t: v0 + slope * (t - t0)

    alpha = [0.0] * n
    for i in range(1, n - 1):
        alpha[i] = (3.0 / h[i]) * (vs[i + 1] - vs[i]) - (3.0 / h[i - 1]) * (vs[i] - vs[i - 1])

    l = [1.0] + [0.0] * (n - 1)
    mu = [0.0] * n
    z = [0.0] * n

    for i in range(1, n - 1):
        l[i] = 2.0 * (ts[i + 1] - ts[i - 1]) - h[i - 1] * mu[i - 1]
        mu[i] = h[i] / l[i]
        z[i] = (alpha[i] - h[i - 1] * z[i - 1]) / l[i]

    l[n - 1] = 1.0
    c = [0.0] * n
    b = [0.0] * (n - 1)
    d = [0.0] * (n - 1)
    a = list(vs[:-1])

    for j in range(n - 2, -1, -1):
        c[j] = z[j] - mu[j] * c[j + 1]
        b[j] = (vs[j + 1] - vs[j]) / h[j] - h[j] * (c[j + 1] + 2.0 * c[j]) / 3.0
        d[j] = (c[j + 1] - c[j]) / (3.0 * h[j])

    def eval_spline(t: float) -> float:
        if t <= ts[0]:
            idx = 0
        elif t >= ts[-1]:
            idx = n - 2
        else:
            lo, hi = 0, n - 2
            while lo <= hi:
                mid = (lo + hi) // 2
                if ts[mid] <= t <= ts[mid + 1]:
                    idx = mid
                    break
                if t < ts[mid]:
                    hi = mid - 1
                else:
                    lo = mid + 1
            else:
                idx = max(0, min(n - 2, lo))
        dt = t - ts[idx]
        return a[idx] + b[idx] * dt + c[idx] * dt * dt + d[idx] * dt * dt * dt

    return eval_spline


def _slice_local_window(
    traj: Sequence[TrajectoryPoint],
    t_lo: float,
    t_hi: float,
    margin_pts: int = 2,
) -> Sequence[TrajectoryPoint]:
    """Wycina lokalne okno węzłów obejmujące [t_lo, t_hi] z marginesem dla splajnu kubicznego."""
    n = len(traj)
    if n <= 2 * margin_pts + 2:
        return traj

    start = 0
    while start + 1 < n and traj[start + 1].t < t_lo:
        start += 1
    end = n - 1
    while end - 1 >= 0 and traj[end - 1].t > t_hi:
        end -= 1

    start = max(0, start - margin_pts)
    end = min(n - 1, end + margin_pts)
    if end <= start:
        start = max(0, start - 1)
        end = min(n - 1, end + 1)
    return traj[start : end + 1]


def _estimate_velocity_from_spline(
    fx: Callable[[float], float],
    fy: Callable[[float], float],
    t: float,
    t_min: float,
    t_max: float,
) -> Vec2:
    """Szacuje wektor prędkości (vx, vy) ze splajnu metodą różnic skończonych w [t_min, t_max]."""
    span = t_max - t_min
    if span <= EPS:
        return (0.0, 0.0)
    h = min(1e-3, span * 0.25)
    t_a = max(t_min, t - h)
    t_b = min(t_max, t + h)
    dt = t_b - t_a
    if dt <= EPS:
        return (0.0, 0.0)
    return ((fx(t_b) - fx(t_a)) / dt, (fy(t_b) - fy(t_a)) / dt)


def _polyline_arc_length(
    traj: Sequence[TrajectoryPoint],
    fx: Callable[[float], float],
    fy: Callable[[float], float],
    t_start: float,
    t_end: float,
) -> float:
    """Oblicza długość łuku trajektorii między t_start a t_end po punktach trajektorii i splajnie."""
    if t_end <= t_start + EPS:
        return 0.0

    # Zbierz punkty pośrednie trajektorii leżące w (t_start, t_end)
    knots = [t_start]
    for p in traj:
        if t_start + EPS < p.t < t_end - EPS:
            knots.append(p.t)
    knots.append(t_end)

    length = 0.0
    px, py = fx(knots[0]), fy(knots[0])
    for t_next in knots[1:]:
        nx, ny = fx(t_next), fy(t_next)
        length += math.hypot(nx - px, ny - py)
        px, py = nx, ny
    return length


class CurvilinearThreatModel(ThreatModel):
    """Architektura 3/4-etapowa dla celów manewrujących (COS/ROT) i danych asynchronicznych.

    Etapy:
        1. Predykcja trajektorii krzywoliniowej (TrajectoryPredictor).
        2. up-CPA: minimum odległości na parach najbliższych czasowo pozycji (hill climbing).
        3. p-CPA: synchronizacja w lokalnym oknie splajnami 3. stopnia + hill climbing.
        4. Ostateczne CPA: metoda złotego podziału (0.618) do rozdzielczości <= resolution_s.
    """

    def __init__(
        self,
        predictor: Optional[TrajectoryPredictor] = None,
        horizon_s: float = 300.0,
        sample_dt_s: float = 2.0,
        resolution_s: float = 1.0,
    ) -> None:
        if horizon_s < 0.0:
            raise ValueError("horizon_s musi być >= 0")
        if sample_dt_s <= 0.0:
            raise ValueError("sample_dt_s musi być > 0")
        if resolution_s <= 0.0:
            raise ValueError("resolution_s musi być > 0")

        self.predictor = predictor or CurvilinearTrajectoryPredictor()
        self.horizon_s = horizon_s
        self.sample_dt_s = sample_dt_s
        self.resolution_s = resolution_s

    @property
    def name(self) -> str:
        return "Curvilinear3Stage"

    def compute_metrics(self, da: ObjectState, target: ObjectState) -> CPAMetrics:
        t_start = max(da.timestamp, target.timestamp)
        traj_da = self.predictor.predict(da, self.horizon_s + (t_start - da.timestamp), self.sample_dt_s)
        traj_t = self.predictor.predict(target, self.horizon_s + (t_start - target.timestamp), self.sample_dt_s)
        return self.compute_metrics_from_trajectories(da, target, traj_da, traj_t)

    def compute_metrics_from_trajectories(
        self,
        da: ObjectState,
        target: ObjectState,
        traj_da: Sequence[TrajectoryPoint],
        traj_t: Sequence[TrajectoryPoint],
    ) -> CPAMetrics:
        """Wykonuje etapy up-CPA -> p-CPA -> złoty podział na dwóch (potencjalnie asynchronicznych) trajektoriach."""
        if not traj_da or not traj_t:
            raise ValueError("Trajektorie nie mogą być puste")

        t_min = max(traj_da[0].t, traj_t[0].t)
        t_max = min(traj_da[-1].t, traj_t[-1].t)
        if t_max < t_min:
            raise ValueError("Trajektorie nie mają wspólnego przedziału czasowego")

        # Etap 2: up-CPA (pary najbliższe czasowo + hill climbing z cache)
        up_idx_t = self._find_up_cpa_index(traj_da, traj_t)
        t_up = max(t_min, min(t_max, traj_t[up_idx_t].t))

        # Etap 3: p-CPA — splajny kubiczne na lokalnym oknie wokół t_up (+ pokrycie t_ref i marginesu bracket)
        t_ref = max(t_min, min(t_max, max(da.timestamp, target.timestamp)))
        window = max(4.0 * self.sample_dt_s, 10.0)
        bracket = max(self.sample_dt_s, 2.0)
        lo = max(t_min, t_up - window)
        hi = min(t_max, t_up + window)

        spline_lo = max(t_min, min(t_ref, lo - bracket))
        spline_hi = min(t_max, max(t_ref, hi + bracket))
        local_da = _slice_local_window(traj_da, spline_lo, spline_hi)
        local_t = _slice_local_window(traj_t, spline_lo, spline_hi)

        da_x = _fit_natural_cubic_spline([p.t for p in local_da], [p.x for p in local_da])
        da_y = _fit_natural_cubic_spline([p.t for p in local_da], [p.y for p in local_da])
        t_x = _fit_natural_cubic_spline([p.t for p in local_t], [p.x for p in local_t])
        t_y = _fit_natural_cubic_spline([p.t for p in local_t], [p.y for p in local_t])

        def dist_at(t: float) -> float:
            return math.hypot(t_x(t) - da_x(t), t_y(t) - da_y(t))

        t_p = self._hill_climb_continuous(dist_at, t_up, lo, hi, step=max(0.5, self.sample_dt_s * 0.25))

        # Etap 4: Złoty podział (współczynnik 0.618) aż do rozdzielczości <= resolution_s
        g_lo = max(spline_lo, t_p - bracket)
        g_hi = min(spline_hi, t_p + bracket)
        t_cpa = self._golden_section_min(dist_at, g_lo, g_hi, self.resolution_s)

        # Weryfikacja braku ruchu względnego oraz brzegu t_min (oddalanie PAST_CPA)
        status: TcpaStatus
        tcpa = t_cpa - t_ref
        p_da0 = (da_x(lo), da_y(lo))
        p_t0 = (t_x(lo), t_y(lo))
        v_da0 = _estimate_velocity_from_spline(da_x, da_y, lo, spline_lo, spline_hi)
        v_t0 = _estimate_velocity_from_spline(t_x, t_y, lo, spline_lo, spline_hi)
        r0 = _vec_sub(p_t0, p_da0)
        v_r0 = _vec_sub(v_t0, v_da0)
        v_r0_sq = _vec_dot(v_r0, v_r0)
        r_dot_vr = _vec_dot(r0, v_r0)

        d_start = dist_at(lo)
        d_mid = dist_at(0.5 * (lo + hi))
        d_end = dist_at(hi)
        if (
            v_r0_sq <= EPS * EPS
            and abs(d_mid - d_start) <= 1e-5
            and abs(d_end - d_start) <= 1e-5
            and abs(dist_at(t_cpa) - d_start) <= 1e-5
        ):
            t_cpa = t_ref
            tcpa = 0.0
            status = "NO_RELATIVE_MOTION"
        elif t_cpa <= t_min + self.resolution_s and abs(lo - t_min) <= EPS:
            if r_dot_vr > EPS * (_vec_norm(r0) * math.sqrt(v_r0_sq) + 1.0):
                # Odległość rośnie już w t_min -> obiekty się oddalają (CPA był w przeszłości)
                t_cpa = t_min
                tcpa = -r_dot_vr / v_r0_sq
                status = "PAST_CPA"
            elif abs(tcpa) <= self.resolution_s * 0.5:
                t_cpa = t_ref
                tcpa = 0.0
                status = "AT_CPA"
            else:
                status = "APPROACHING"
        else:
            if abs(tcpa) <= self.resolution_s * 0.5:
                tcpa = 0.0
                status = "AT_CPA"
            elif tcpa > 0.0:
                status = "APPROACHING"
            else:
                status = "PAST_CPA"

        cpa_1 = (da_x(t_cpa), da_y(t_cpa))
        cpa_2 = (t_x(t_cpa), t_y(t_cpa))
        dcpa = math.hypot(cpa_2[0] - cpa_1[0], cpa_2[1] - cpa_1[1])

        # Długości łuków od t_ref do t_cpa (dokładniejsze niż cięciwa dla ruchu krzywoliniowego)
        if status == "APPROACHING":
            d_1 = _polyline_arc_length(local_da, da_x, da_y, t_ref, t_cpa)
            d_3 = _polyline_arc_length(local_t, t_x, t_y, t_ref, t_cpa)
        else:
            d_1 = 0.0
            d_3 = 0.0
        d_2 = dcpa

        # Prędkości chwilowe w punkcie CPA (uwzględniają COS)
        v_t_cpa = _vec_norm(_estimate_velocity_from_spline(t_x, t_y, t_cpa, spline_lo, spline_hi))
        v_o_cpa = _vec_norm(_estimate_velocity_from_spline(da_x, da_y, t_cpa, spline_lo, spline_hi))
        if v_t_cpa <= EPS:
            v_t_cpa = target.resolved_sog_cog()[0]
        if v_o_cpa <= EPS:
            v_o_cpa = da.resolved_sog_cog()[0]

        cpaiuot = (dcpa / v_t_cpa) if (dcpa > EPS and v_t_cpa > EPS) else (0.0 if dcpa <= EPS else math.inf)
        if status in ("PAST_CPA", "NO_RELATIVE_MOTION"):
            tbh = 0.0 if (status == "NO_RELATIVE_MOTION" and dcpa <= EPS) else math.inf
        elif v_o_cpa > EPS:
            tbh = (d_1 + d_2 + d_3) / v_o_cpa
        elif v_t_cpa > EPS:
            tbh = tcpa + cpaiuot
        else:
            tbh = 0.0 if dcpa <= EPS else math.inf

        return CPAMetrics(
            variant="curvilinear",
            cpa=cpa_2,
            cpa_da=cpa_1,
            dcpa=dcpa,
            d_cpa=d_3,
            tcpa=tcpa,
            tcpa_status=status,
            tcpa_interpretation=_interpret_tcpa(status),
            cpaiuot=cpaiuot,
            tbh=tbh,
            d_1=d_1,
            d_2=d_2,
            d_3=d_3,
        )

    @staticmethod
    def _nearest_point_by_time(traj: Sequence[TrajectoryPoint], t_target: float) -> TrajectoryPoint:
        lo, hi = 0, len(traj) - 1
        while lo < hi:
            mid = (lo + hi) // 2
            if traj[mid].t < t_target:
                lo = mid + 1
            else:
                hi = mid
        if lo > 0 and abs(traj[lo - 1].t - t_target) < abs(traj[lo].t - t_target):
            return traj[lo - 1]
        return traj[lo]

    def _find_up_cpa_index(self, traj_da: Sequence[TrajectoryPoint], traj_t: Sequence[TrajectoryPoint]) -> int:
        cache: dict[int, float] = {}

        def pair_dist(idx: int) -> float:
            cached = cache.get(idx)
            if cached is not None:
                return cached
            pt = traj_t[idx]
            pda = self._nearest_point_by_time(traj_da, pt.t)
            val = math.hypot(pt.x - pda.x, pt.y - pda.y)
            cache[idx] = val
            return val

        # Kilka punktów startowych + lokalny hill climbing, żeby uniknąć minimów lokalnych
        n = len(traj_t)
        seeds = sorted({0, n // 4, n // 2, (3 * n) // 4, n - 1})
        best_idx = 0
        best_dist = math.inf

        for start in seeds:
            idx = start
            cur = pair_dist(idx)
            while True:
                moved = False
                if idx > 0:
                    d_left = pair_dist(idx - 1)
                    if d_left < cur:
                        idx -= 1
                        cur = d_left
                        moved = True
                        continue
                if idx + 1 < n:
                    d_right = pair_dist(idx + 1)
                    if d_right < cur:
                        idx += 1
                        cur = d_right
                        moved = True
                if not moved:
                    break
            if cur < best_dist:
                best_dist = cur
                best_idx = idx
        return best_idx

    @staticmethod
    def _hill_climb_continuous(
        fn: Callable[[float], float],
        t0: float,
        lo: float,
        hi: float,
        step: float,
    ) -> float:
        cur_t = t0
        cur_val = fn(cur_t)
        cur_step = step
        while cur_step >= 0.05:
            t_left = max(lo, cur_t - cur_step)
            t_right = min(hi, cur_t + cur_step)
            v_left = fn(t_left)
            v_right = fn(t_right)
            if v_left < cur_val and v_left <= v_right:
                cur_t, cur_val = t_left, v_left
            elif v_right < cur_val:
                cur_t, cur_val = t_right, v_right
            else:
                cur_step *= 0.5
        return cur_t

    @staticmethod
    def _golden_section_min(
        fn: Callable[[float], float],
        a: float,
        b: float,
        resolution_s: float,
    ) -> float:
        if resolution_s <= 0.0:
            raise ValueError("resolution_s musi być > 0")
        if b - a <= resolution_s:
            return 0.5 * (a + b)

        c = b - GOLDEN_RATIO_INV * (b - a)
        d = a + GOLDEN_RATIO_INV * (b - a)
        fc = fn(c)
        fd = fn(d)

        while (b - a) > resolution_s:
            if fc <= fd:
                b = d
                d = c
                fd = fc
                c = b - GOLDEN_RATIO_INV * (b - a)
                fc = fn(c)
            else:
                a = c
                c = d
                fc = fd
                d = a + GOLDEN_RATIO_INV * (b - a)
                fd = fn(d)

        return 0.5 * (a + b)
