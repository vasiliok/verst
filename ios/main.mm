/// @file
/// verst iPhone app: a full-screen map drawn with OpenGL ES 3.0.
///
/// A thin UIKit shell around the shared C++ core: open_map() gives the map provider
/// for the bundled map, which delivers ready-to-draw pieces, and Vrst_tile_renderer
/// draws them, exactly as in the desktop viewer. The app does not know how the map
/// is stored. All map layers
/// are always on. This file only adds the GL context (GLKView), touch gestures, the
/// GPS position (CoreLocation), a stats line and a toolbar.
///
/// Gestures: one-finger drag = pan, pinch = zoom (and pan with the two fingers),
/// two-finger twist = rotate, double tap = zoom in, two-finger tap = zoom out.
/// Launch arguments `--center <lat> <lon>` and `--mpp <metres>` set the start view,
/// like navview; `--log-dir <dir>` puts the session logs elsewhere (Simulator);
/// `--scenario <name>` plays a test scenario (scenario.h) after the first frame;
/// `--download <id>[,<id>...]` queues Geofabrik extracts as one region (development);
/// `--import-region <folder>` copies an osm2nav folder in as a region (development);
/// `--follow on|heading` starts in a follow mode of the location button;
/// `--stuck-ms <ms>` logs a worker as "stuck" sooner than kStuckMs (to test the dump);
/// `--record <s>` records the camera path for s seconds from the first frame (debug
/// menu "Record activity" does the same by hand; the result plays as a scenario);
/// `--gpx <file>` replays a GPX track (Documents/tracks or a full path) at `--speed <x>`
/// times its recorded pace (default 10), the camera following the marker. VrstDebugOverlay (clock, frame numbers, touches and gesture names)
/// is on at start for screen recordings; a tap on the stats box hides or shows it.
/// The "Log" button (or `--console` at launch) splits the screen: VrstDebugConsole on
/// top (the map provider's status live and the session log as it is written), the map
/// below, still usable; the console can also take the whole screen.

#include "render/gl_api.h"  // OpenGL ES 3.0; before GLKit so the ES3 header wins

#import <CoreLocation/CoreLocation.h>
#import <UniformTypeIdentifiers/UniformTypeIdentifiers.h>
#import <GLKit/GLKit.h>
#import <UIKit/UIKit.h>

#import "debug_console.h"
#import "debug_overlay.h"
#import "catalog_controller.h"
#import "download_manager.h"
#import "maps_controller.h"
#import "pin_card.h"
#import "region_store.h"
#import "root_controller.h"
#import "search_controller.h"

#include <sys/utsname.h>

#include <algorithm>
#include <cmath>
#include <exception>
#include <memory>
#include <optional>
#include <set>
#include <stdexcept>

#include "render/glyph_atlas.h"
#include "session/gpx_track.h"
#include "render/map_labels.h"
#include "render/map_renderer.h"
#include "provider/map_provider.h"
#include "provider/map_scene.h"
#include "geometry/region_outline.h"
#include "route/reroute_rules.h"
#include "route/route_tracker.h"
#include "session/activity_recorder.h"
#include "session/scenario.h"
#include "session/session_log.h"
#include "render/tile_renderer.h"

using namespace nav;

/// GPU byte budget of the tile cache; a phone has less memory to spare than a desktop.
static constexpr Vrst_size kTileBudget = 96u << 20;
/// Session log files kept on the phone; older ones are deleted at launch.
static constexpr Vrst_size kKeepSessions = 20;
/// A display-link gap longer than this (ms) is logged as a main-thread stall.
static constexpr double kStallMs = 34;
/// Side of the round buttons on the map (location, record, play), points.
static constexpr CGFloat kRoundButtonSize = 44;
/// What the location button does to the camera, like a phone map app.
enum class Vrst_follow { Off, Follow, Heading };
/// Seconds for the camera to cover most (63%) of the way to the followed position.
static constexpr double kFollowSeconds = 0.3;
/// Heading mode: the position sits this far down the screen (0 top, 1 bottom), so the
/// road ahead shows.
static constexpr double kHeadingDotY = 0.7;
/// GPS course is used only above this speed, m/s; slower, the last heading stays.
static constexpr double kMinCourseSpeed = 1.5;
/// Between two GPS fixes the position moves on along the course for at most this long, s.
static constexpr double kMaxPredictSeconds = 2;
/// Metres per degree of latitude.
static constexpr double kMetresPerDegree = 111320;
/// Off the route again sooner than this after a reroute waits, s (no retry storm when
/// there is no route from here).
static constexpr double kRerouteGap = 10;
/// The direction of travel holds this long after the last course (a stop at a light), s.
static constexpr double kCourseHoldSeconds = 10;

/// Adds the situation of a route from a moving car to its log record: rule used, road
/// type, road, speed, heading, U-turns and the events ahead ("X120 R600").
/// @param rec Record of the route.
/// @param r Route.
static void add_situation(Vrst_log_record& rec, const Vrst_route& r) {
  rec.count("uturns", r.uturns);
  const Vrst_road_situation& s = r.situation;
  if (!s.found) return;
  std::string ahead;
  for (const Vrst_road_event& e : s.ahead)
    ahead += (ahead.empty() ? "" : " ") + std::string(1, event_code(e.kind)) + std::to_string(std::lround(e.ahead_m)) +
             (e.uturn_ok ? "" : "!");
  rec.text("strategy", strategy_name(r.strategy))
      .text("road_type", road_type_name(s.type))
      .text("road", s.road)
      .num("kmh", s.motion.speed_kmh, 0)
      .num("heading", s.motion.heading_deg, 0)
      .text("ahead", ahead);
}

/// Stats line of a situation, short enough for the box (the road name is in the log):
/// "TOWN 48 km/h X120 R600 -> no uturn".
/// @param s Situation.
/// @return Text.
static NSString* situation_line(const Vrst_road_situation& s) {
  if (!s.found) return @"ROAD none near";
  static NSString* const kRule[] = {@"any", @"forward", @"roundabout", @"no uturn"};  // by Vrst_reroute_strategy
  NSMutableString* line =
      [NSMutableString stringWithFormat:@"%@ %.0f km/h", @(road_type_name(s.type)).uppercaseString, s.motion.speed_kmh];
  for (Vrst_size i = 0; i < s.ahead.size() && i < 2; ++i)
    [line appendFormat:@" %c%.0f", event_code(s.ahead[i].kind), s.ahead[i].ahead_m];
  [line appendFormat:@" -> %@", kRule[static_cast<int>(decide(s).strategy)]];
  return line;
}

/// Course from one point to another.
/// @param a Start.
/// @param b End.
/// @return Degrees clockwise from north; NAN when the points are equal.
static double bearing_deg(Vrst_latlon a, Vrst_latlon b) {
  const double dy = b.lat - a.lat, dx = (b.lon - a.lon) * std::cos(a.lat * kPi / 180);
  if (dx == 0 && dy == 0) return NAN;
  return std::fmod(std::atan2(dx, dy) * 180 / kPi + 360, 360);
}

/// A point moved along a course (flat earth, fine over the few metres of a prediction).
/// @param p Start.
/// @param course_deg Degrees clockwise from north.
/// @param metres Distance.
/// @return Moved point.
static Vrst_latlon moved(Vrst_latlon p, double course_deg, double metres) {
  const double c = course_deg * kPi / 180;
  return {p.lat + metres * std::cos(c) / kMetresPerDegree,
          p.lon + metres * std::sin(c) / (kMetresPerDegree * std::cos(p.lat * kPi / 180))};
}
/// Seconds for a zoom button step to cover most (63%) of its zoom.
static constexpr double kZoomButtonSeconds = 0.08;
/// Build configuration, for the launch record (Debug code runs several times slower).
#ifdef NDEBUG
static constexpr const char* kBuildConfig = "release";
#else
static constexpr const char* kBuildConfig = "debug";
#endif
/// CPU architecture, for the launch record (floating point may round differently).
#if defined(__aarch64__)
static constexpr const char* kArch = "arm64";
#elif defined(__x86_64__)
static constexpr const char* kArch = "x86_64";
#else
static constexpr const char* kArch = "other";
#endif
/// A worker this long on one piece is logged as "stuck" with its exact input, ms.
static constexpr double kStuckMs = 2000;
/// Most "stuck" records per session (each may hold thousands of points).
static constexpr Vrst_size kMaxStuckDumps = 20;
/// Camera box when no map is open: most of the inhabited world.
static constexpr Vrst_geo_box kWorldBox{{-60.0, -170.0}, {75.0, 170.0}};
/// NSUserDefaults key of the travel mode ("who I am": car, bike, walk).
static NSString* const kTravelModeKey = @"travel_mode";
/// NSUserDefaults key start of the saved way back of a region ("way_back.<region id>").
static NSString* const kWayBackKey = @"way_back.";

/// Seconds a finger must rest on the map to drop a pin.
static constexpr double kHoldSeconds = 1.0;

/// File name start of recorded activity in Documents/scenarios.
static NSString* const kRecordingPrefix = @"rec-";
/// Seconds between two console refreshes while it is open.
static constexpr double kConsoleSeconds = 0.25;

/// Map controller (whole screen, or below the console in Split). Owns the shared C++ map state and turns UIKit touch
/// gestures into camera changes; draws only when something changed.
@interface VrstMapController
    : GLKViewController <UIGestureRecognizerDelegate, CLLocationManagerDelegate, UIDocumentPickerDelegate>
/// Debug console with the provider status and the session log ("Log" button); placed
/// by VrstRootController, fed by this controller. Set before the view loads.
@property(nonatomic, strong) VrstDebugConsole* console;
/// A point or place shared to the app (verst://share from the share extension): shown
/// like a picked search result once the map is drawn; without a result, the search
/// screen opens with the text.
/// @param text Coordinates, a map link or an address.
/// @param items What was shared, for the log.
- (void)showShared:(NSString*)text items:(NSString*)items;
@end

@implementation VrstMapController {
  /// Map data of the shown region: pieces, places, status; null when no map is open.
  std::unique_ptr<Vrst_map_provider> _map;
  /// Regions on the phone (Documents/regions).
  VrstRegionStore* _store;
  /// The region shown; nil when no map is open.
  VrstRegion* _region;
  /// Regions being downloaded, merged and converted on the phone.
  VrstDownloadManager* _downloads;
  /// Maps toolbar item; shows the progress of a region being made.
  UIBarButtonItem* _mapsItem;
  /// `--download <id>[,<id>...]`: Geofabrik extracts queued as one region at launch.
  NSString* _launchDownload;
  /// Geofabrik list for `--download`.
  VrstCatalog* _launchCatalog;
  /// `--import-region <folder>` (repeatable): copied into the store at launch.
  NSMutableArray<NSString*>* _importFolders;
  /// --center or --mpp was given: the first region opens there, not at its saved camera.
  BOOL _launchView;
  /// Start rotation (saved camera of the region), radians.
  Vrst_float64 _startAngle;
  /// Folder of the label fonts in the app bundle.
  NSString* _fontDir;
  /// The Maps screen was shown by itself once (no map at launch).
  BOOL _mapsOffered;
  /// World origin, start views and the area on screen, from the map extent.
  Vrst_map_frame _mapFrame;
  /// Provider work after the last frame: threads, busy workers, settled.
  Vrst_provider_status _mapStatus;
  /// GPU tile cache and map drawing.
  Vrst_tile_renderer _tiles;
  /// Frame counter for the tile cache.
  Vrst_uint64 _frame;
  /// Overlay renderer: GPS position marker and labels.
  Vrst_map_renderer _renderer;
  /// Place name labels, laid out on every draw.
  Vrst_map_labels _labels;
  /// SDF glyphs of the label characters, from the bundled fonts.
  Vrst_glyph_atlas _atlas;
  /// Draw place names (Names button).
  BOOL _showLabels;
  /// Current camera.
  Vrst_view _view;
  /// Display switches changed by the toolbar; map layers stay at their default (all on).
  Vrst_tile_draw_options _opt;
  /// GPS position updates.
  CLLocationManager* _location;
  /// A GPS position is known.
  BOOL _hasFix;
  /// Last GPS position.
  Vrst_latlon _fix;
  /// Horizontal accuracy of _fix in metres.
  Vrst_float64 _fixAccuracy;
  /// Start view center: kDefaultPoint or --center.
  Vrst_latlon _startCenter;
  /// Start zoom in ground metres per screen point: kDefaultMetresPerPoint or --mpp.
  Vrst_float64 _startMpp;
  /// Scale that fits the whole map: zoom 1x in the stats and the zoom-out limit.
  Vrst_float64 _initialScale;
  /// Data opened and mesh built.
  BOOL _loaded;
  /// Renderer initialised.
  BOOL _glReady;
  /// Start view applied; needs the drawable size, known only at the first draw.
  BOOL _viewSet;
  /// Pinch centroid of the previous pinch event, in view points, for two-finger pan.
  CGPoint _lastCentroid;
  /// Touch count of the previous pinch event; a change means the centroid jumps.
  NSUInteger _lastTouches;
  /// OpenGL ES 3.0 context of the GLKView.
  EAGLContext* _context;
  /// Counts, zoom and errors in the top-left corner.
  UILabel* _stats;
  /// Place names toggle, kept to update its tint.
  UIBarButtonItem* _namesItem;
  UIBarButtonItem* _roadsItem;  ///< Road class menu button.
  /// Load error shown instead of the map, or nil.
  NSString* _error;
  /// Clock, frame numbers, touches and gesture names for screen recordings.
  VrstDebugOverlay* _debug;
  /// Vrst_session_log::appended() when the console was last fed.
  Vrst_uint64 _consoleSeen;
  /// [self now] when the console was last fed.
  double _consoleFedAt;
  /// View scale when the running pinch began, for its "xfactor" text.
  Vrst_float64 _pinchStartScale;
  /// Rotation of the running twist so far, in radians.
  Vrst_float64 _rotationSum;
  /// Vrst_tile_renderer::uploaded() after the previous frame.
  Vrst_uint64 _lastUploaded;
  /// Session log: frames, touches, gestures, tiles, stalls (Documents/logs).
  Vrst_session_log _log;
  /// CACurrentMediaTime() at launch; every `t` in the log and on the clock is relative to it.
  CFTimeInterval _t0;
  /// When the first redraw since the last frame was asked for; 0 = none pending.
  CFTimeInterval _queuedAt;
  /// UITouch.timestamp of the newest touch change seen.
  CFTimeInterval _lastTouchAt;
  /// Test scenario playing (or played); see scenario.h.
  std::optional<Vrst_scenario> _scenario;
  /// Scenario named by `--scenario`, started after the first frame; nil when none.
  NSString* _launchScenario;
  /// `--console`: open the console after the first frame.
  BOOL _launchConsole;
  /// `--record <s>`: record activity from the first frame for this long; 0 = not asked.
  double _launchRecordSeconds;
  /// [self now] when a `--record` recording stops; 0 = none running.
  double _recordStopAt;
  /// Scenario steps logged so far; a slow frame can pass several steps at once.
  Vrst_size _loggedSteps;
  /// `t` of the last "queue" record.
  double _lastQueueLog;
  /// The last "queue" record said settled: no more until loading starts again.
  BOOL _queueLoggedSettled;
  /// "stuck" records written: worker, piece and step text of each (one per area).
  std::set<std::string> _stuckDumped;
  /// Time on one piece after which a worker counts as stuck, ms (kStuckMs, or `--stuck-ms`).
  double _stuckMs;
  /// View size at the last layout pass; a redraw is needed only when it changes.
  CGSize _laidOutSize;
  /// CACurrentMediaTime() when a test scenario last moved the camera; 0 = never.
  CFTimeInterval _lastMoveAt;
  /// Pinch recognizer: may run together with _rotateRecognizer, nothing else.
  UIPinchGestureRecognizer* _pinchRecognizer;
  /// Two-finger twist recognizer; see _pinchRecognizer.
  UIRotationGestureRecognizer* _rotateRecognizer;
  /// GPS track being replayed (GPX); empty when none is loaded.
  Vrst_gpx_track _track;
  /// Name of the loaded track file, for the menu, the banner and the log.
  NSString* _trackName;
  /// The track still has to be uploaded to the GPU (needs the GL context: next draw).
  BOOL _trackDirty;
  /// Playback position in track seconds (0 = first point).
  double _trackTime;
  /// Playback speed: track seconds per real second (--speed, default 10).
  double _trackSpeed;
  /// Playback running.
  BOOL _trackPlaying;
  /// Camera path being recorded as a scenario (record button).
  Vrst_activity_recorder _recorder;
  /// Round location button; its icon shows the follow mode.
  UIButton* _locateButton;
  /// Follow mode of the location button.
  Vrst_follow _follow;
  /// GPS course of travel, degrees clockwise from north; valid when _hasCourse.
  double _course;
  /// A course was seen while moving fast enough (kMinCourseSpeed).
  BOOL _hasCourse;
  /// [self now] of the last course; it holds kCourseHoldSeconds (heading).
  double _courseAt;
  /// Real ground speed of the last fix, km/h (a replayed track: its own speed, not times
  /// the playback speed).
  double _travelKmh;
  /// Ground speed of the last fix, m/s on screen time (a replayed track: times its speed).
  double _speed;
  /// [self now] when _fix arrived; the position moves on from there (predictedFix).
  double _fixTime;
  /// Follow mode was turned on by the first fix once; later fixes leave the mode alone.
  BOOL _autoFollowed;
  /// World point the follow camera keeps at its screen place (followDotY); eases toward
  /// the position. Valid when _anchorSet.
  Vrst_vec2d _followAnchor;
  /// _followAnchor is set; cleared when the follow mode changes.
  BOOL _anchorSet;
  /// Map rotation to ease toward once (north up after Heading mode); NAN = none.
  double _angleTarget;
  /// Round eye button: hides or shows the info boxes (stats and debug overlay).
  UIButton* _boxesButton;
  /// Round magnifier button under the eye: the address search screen.
  UIButton* _searchButton;
  /// A search result is pinned on the map (_pin).
  BOOL _hasPin;
  /// Position of the pinned search result.
  Vrst_latlon _pin;
  /// Text of the last search, shown again when the search screen reopens.
  NSString* _lastQuery;
  /// Card of the pin: place, route, travel mode, Route / Start here.
  VrstPinCard* _card;
  /// Bottoms of the lower round buttons on the toolbar (card hidden).
  NSArray<NSLayoutConstraint*>* _buttonsAboveBar;
  /// Bottoms of the lower round buttons on the card (card shown).
  NSArray<NSLayoutConstraint*>* _buttonsAboveCard;
  /// A start pin is set ("Start here"); routes start there instead of the GPS position.
  BOOL _hasStart;
  /// Position of the start pin.
  Vrst_latlon _startPin;
  /// The route shown; empty when none.
  std::vector<Vrst_latlon> _route;
  /// Travel mode of routes (saved under kTravelModeKey).
  Vrst_travel_mode _mode;
  /// Serial queue the routes are computed on; leaveRegion waits for it before closing the map.
  dispatch_queue_t _routeQueue;
  /// Number of the newest route request; a slower older result is dropped.
  Vrst_uint64 _routeRequest;
  /// A route waits for the first GPS fix (Route, or a shared point, before GPS knew where we are).
  BOOL _routeWhenFix;
  /// Way back of the last route, kept (saved per region) and drawn only on request; empty = none.
  std::vector<Vrst_latlon> _back;
  /// Card line of the way back ("45.1 km - 29 min (car)").
  NSString* _backSummary;
  /// Card line of the outbound route.
  NSString* _thereSummary;
  /// The way back is drawn instead of the outbound route.
  BOOL _showingBack;
  /// Follows the GPS position along the shown route to reroute when it is left; nullopt
  /// when no route is shown or it starts at a start pin instead of the GPS position.
  std::optional<Vrst_route_tracker> _tracker;
  /// Time of the last reroute request ([self now]).
  double _rerouteAt;
  /// Stats line of the car's situation while a route is followed; nil = none yet.
  NSString* _roadLine;
  /// [self now] when _roadLine was made (once a second).
  double _roadLineAt;
  /// `--search <text>`: open the search screen with this text after the first frame.
  NSString* _launchSearch;
  /// `--search-pick <text>`: show the first result of this text after the first frame.
  NSString* _launchSearchPick;
  /// Text shared to the app (showShared:), shown after the next frame.
  NSString* _pendingShare;
  /// Zoom still to apply from the zoom buttons, natural log of the factor (0 = none).
  double _pendingZoomLog;
  /// `--follow on|heading`: follow mode to start with.
  Vrst_follow _launchFollow;
  /// Round record button: start, or stop and save.
  UIButton* _recordButton;
  /// Round play button: pick a recording to play, or stop playing.
  UIButton* _playButton;
  /// Track file named by `--gpx`, loaded and played after the map is ready; nil = none.
  NSString* _launchGpx;
  /// `t` of the last banner update of the playing track.
  double _trackBannerAt;
}

/// Uses a GLKView as the root view.
- (void)loadView {
  self.view = [[GLKView alloc] initWithFrame:UIScreen.mainScreen.bounds];
}

/// Creates the GL context, loads the map and builds the overlay and gestures.
- (void)viewDidLoad {
  [super viewDidLoad];
  _t0 = CACurrentMediaTime();
  [self openLog];
  [self writeExampleScenario];
  _startCenter = kDefaultPoint;
  _trackSpeed = 10;
  _startMpp = kDefaultMetresPerPoint;
  _stuckMs = kStuckMs;
  _angleTarget = NAN;
  _routeQueue = dispatch_queue_create("verst.route", DISPATCH_QUEUE_SERIAL);
  _rerouteAt = -INFINITY;
  _mode = static_cast<Vrst_travel_mode>(std::clamp<NSInteger>(
      [NSUserDefaults.standardUserDefaults integerForKey:kTravelModeKey], 0, static_cast<NSInteger>(Vrst_travel_mode::Foot)));
  [self parseArguments];

  _context = [[EAGLContext alloc] initWithAPI:kEAGLRenderingAPIOpenGLES3];
  GLKView* v = (GLKView*)self.view;
  v.context = _context;
  v.delegate = self;
  v.drawableColorFormat = GLKViewDrawableColorFormatRGBA8888;
  v.drawableMultisample = GLKViewDrawableMultisample4X;
  v.drawableStencilFormat = GLKViewDrawableStencilFormat8;  // region outline (draw_region)
  self.paused = YES;  // draw on demand, not 60 times a second
  self.resumeOnDidBecomeActive = NO;
  [EAGLContext setCurrentContext:_context];

  _fontDir = [NSBundle.mainBundle.resourcePath stringByAppendingPathComponent:@"fonts"];
  try {
    _renderer.init_overlays();
    _tiles.init();
    _glReady = YES;
  } catch (const std::exception& e) {
    _error = [NSString stringWithFormat:@"cannot start OpenGL: %s", e.what()];
    _log.record("error", [self now]).text("what", e.what());
  }
  NSString* docs = NSSearchPathForDirectoriesInDomains(NSDocumentDirectory, NSUserDomainMask, YES).firstObject;
  _store = [[VrstRegionStore alloc] initWithRoot:[docs stringByAppendingPathComponent:@"regions"]];
  for (NSString* folder in _importFolders) {
    NSError* err = nil;
    VrstRegion* r = [_store importFolder:folder error:&err];
    Vrst_log_record rec = _log.record("region", [self now]);
    rec.text("event", "import").text("folder", folder.UTF8String).flag("ok", r != nil);
    if (r) {
      _store.activeId = r.regionId;
    } else {
      rec.text("error", err.localizedDescription.UTF8String ?: "");
    }
  }
  _downloads = [[VrstDownloadManager alloc] initWithRoot:_store.root];
  __weak VrstMapController* weakSelf = self;
  _downloads.logHandler = ^(NSString* type, NSDictionary<NSString*, id>* fields) { [weakSelf logRecord:type fields:fields]; };
  _downloads.readyHandler = ^(NSString* rid) { [weakSelf regionReady:rid]; };
  [NSNotificationCenter.defaultCenter addObserver:self selector:@selector(downloadsChanged)
                                             name:VrstDownloadsChangedNotification object:nil];
  if (_glReady) [self openRegion:[self startRegion]];
  if (_launchDownload) [self queueLaunchDownload];
  if (_launchGpx && _loaded) [self loadTrack:_launchGpx];
  [self buildOverlay];
  [self addGestures];
  [self startLocation];
}

// --- regions ---------------------------------------------------------------------

/// The region to open at launch: the one shown last, else the first on the phone.
/// @return Region, or nil when the phone has none.
- (nullable VrstRegion*)startRegion {
  if (NSString* rid = _store.activeId)
    if (VrstRegion* r = [_store regionWithId:rid]) return r;
  return [_store regions].firstObject;
}

/// Leaves the shown region: saves its camera, stops what is tied to it (recording,
/// test, follow mode), closes the provider and empties the tile cache.
- (void)leaveRegion {
  if (_region && _viewSet) {
    const Vrst_latlon c = _mapFrame.to_latlon(_view.center);
    const double mpp = [self pxPerPoint] * std::cos(c.lat * kPi / 180) / _view.scale;
    [_store saveCamera:{c.lat, c.lon, mpp, _view.angle} forRegion:_region.regionId];
  }
  [self stopRecording];
  [self stopScenario];
  [self setFollow:Vrst_follow::Off];
  if (!_track.empty()) _trackDirty = YES;  // its world coordinates change with the region
  dispatch_sync(_routeQueue, ^{});  // a route being computed still reads the map
  [self clearRoutePins];
  _map.reset();  // stops the workers
  if (_glReady) {
    [EAGLContext setCurrentContext:_context];
    _tiles.clear();
  }
  _mapStatus = {};
  _stuckDumped.clear();
  _hasPin = NO;  // the pin belongs to the region it was found in
  _region = nil;
  [self updateIdleTimer];
}

/// Shows a region (or no map): opens its data, places the labels, loads its outline and
/// restores its camera (the whole region the first time). A region that fails to open
/// is logged and shown as an error; the map is then empty.
/// @param r Region, or nil for no map.
- (void)openRegion:(nullable VrstRegion*)r {
  [self leaveRegion];
  CFTimeInterval step = CACurrentMediaTime();
  // Milliseconds since the previous step, for the "region" record.
  const auto lap = [&step] {
    const CFTimeInterval now = CACurrentMediaTime();
    const double ms = (now - step) * 1000;
    step = now;
    return ms;
  };
  _error = nil;
  if (r) {
    try {
      _map = open_map(r.path.UTF8String, {.threads = 2, .record_events = true});  // events: "build" records
      _mapFrame = Vrst_map_frame(_map->extent());
    } catch (const std::exception& e) {
      _map.reset();
      _error = [NSString stringWithFormat:@"cannot open %@: %s", r.name, e.what()];
      _log.record("error", [self now]).text("what", e.what()).text("region", r.regionId.UTF8String);
      r = nil;
    }
  }
  if (!r) _mapFrame = Vrst_map_frame(kWorldBox);
  const double open_ms = lap();
  const std::vector<Vrst_map_place> places = _map ? _map->places() : std::vector<Vrst_map_place>{};
  try {
    _labels.build(places, _mapFrame);
    std::vector<std::string> fonts;
    for (const std::string_view f : kLabelFontFiles) fonts.push_back(std::string(_fontDir.UTF8String) + "/" + std::string(f));
    _atlas.build(fonts, _labels.codepoints());
    _labels.measure(_atlas);
    [EAGLContext setCurrentContext:_context];
    _renderer.set_label_atlas(_atlas);
    _showLabels = YES;
  } catch (const std::exception& e) {
    _showLabels = NO;
    _log.record("error", [self now]).text("what", e.what());
  }
  const double labels_ms = lap();
  Vrst_size outline_points = 0;
  if (!r) {
    _renderer.set_region_everywhere();
  } else {
    std::vector<Vrst_poly_ring> rings;
    for (NSString* f in r.polyFiles) {
      NSString* text = [NSString stringWithContentsOfFile:f encoding:NSUTF8StringEncoding error:nil];
      try {
        for (Vrst_poly_ring& ring : parse_poly(text.UTF8String ?: "")) rings.push_back(std::move(ring));
      } catch (const std::exception& e) {
        _log.record("error", [self now]).text("what", e.what()).text("poly", f.lastPathComponent.UTF8String);
      }
    }
    if (rings.empty()) {
      _renderer.clear_region();  // no outline known: no border, no grid
    } else {
      const Vrst_region_shape shape = region_shape(rings);
      for (const std::vector<Vrst_vec2d>& o : shape.outlines) outline_points += o.size();
      _renderer.set_region(shape, _mapFrame.center());
    }
  }
  _region = r;
  [self updateIdleTimer];
  if (r) _store.activeId = r.regionId;
  [self loadWayBack];  // the way back of the last route here, offered on the card
  // Camera: launch arguments, else the region's saved camera, else the whole region.
  VrstRegionCamera cam{};
  if (_launchView) {
    _launchView = NO;
  } else if (r && [_store camera:&cam forRegion:r.regionId]) {
    _startCenter = {cam.lat, cam.lon};
    _startMpp = cam.mpp;
    _startAngle = cam.angle;
  } else {
    _startMpp = 0;  // fit
    _startAngle = 0;
  }
  _viewSet = NO;  // the next draw applies the start view (it needs the drawable size)
  _loaded = YES;
  Vrst_log_record rec = _log.record("region", [self now]);
  rec.text("event", "open")
      .text("id", r ? r.regionId.UTF8String : "")
      .text("name", r ? r.name.UTF8String : "no map")
      .num("open_ms", open_ms, 1)
      .num("labels_ms", labels_ms, 1)
      .count("places", places.size())
      .count("outline_points", outline_points);
  if (_map)
    for (const std::string& line : _map->describe()) _log.record("map", [self now]).text("info", line);
  [self redraw];
}

/// Toolbar: the Maps screen (regions on the phone; switch, delete).
- (void)onMaps {
  _log.record("ui", [self now]).text("event", "button_maps");
  VrstMapsController* maps = [[VrstMapsController alloc] initWithStore:_store manager:_downloads];
  __weak VrstMapController* weak = self;
  maps.chooseHandler = ^(NSString* rid) { [weak switchToRegion:rid]; };
  maps.releaseHandler = ^(NSString* rid) { [weak releaseRegion:rid]; };
  maps.deleteHandler = ^(NSString* rid) { [weak regionDeleted:rid]; };
  UINavigationController* nav = [[UINavigationController alloc] initWithRootViewController:maps];
  [self presentViewController:nav animated:YES completion:nil];
}

/// Maps screen: show another region.
/// @param regionId Region folder name.
- (void)switchToRegion:(NSString*)regionId {
  if ([regionId isEqualToString:_region.regionId ?: @""]) return;
  _log.record("region", [self now])
      .text("event", "switch")
      .text("from", _region ? _region.regionId.UTF8String : "")
      .text("to", regionId.UTF8String);
  [self openRegion:[_store regionWithId:regionId]];
}

// --- address search ---------------------------------------------------------------

- (void)showShared:(NSString*)text items:(NSString*)items {
  _log.record("share", [self now]).text("text", text.UTF8String ?: "").text("items", items.UTF8String ?: "");
  [self.presentedViewController dismissViewControllerAnimated:NO completion:nil];
  _pendingShare = [text copy];
  [self redraw];
}

/// Magnifier button: the search screen over the shown region, nearest to the screen
/// center first.
- (void)onSearch {
  _log.record("ui", [self now]).text("event", "button_search");
  VrstSearchController* s = [[VrstSearchController alloc] initWithQuery:_lastQuery ?: @""
                                                                hasIndex:_map && _map->has_search()
                                                                  hasPin:_hasPin];
  __weak VrstMapController* weak = self;
  s.searchHandler = ^NSArray<VrstSearchHit*>*(NSString* text) { return [weak searchFor:text]; };
  s.pickHandler = ^(VrstSearchHit* hit) { [weak showHit:hit]; };
  s.clearPinHandler = ^{ [weak clearPin]; };
  UINavigationController* nav = [[UINavigationController alloc] initWithRootViewController:s];
  [self presentViewController:nav animated:YES completion:nil];
}

/// Searches the shown region and logs the query with its time.
/// @param text What the user typed.
/// @return Results, best first.
- (NSArray<VrstSearchHit*>*)searchFor:(NSString*)text {
  constexpr Vrst_size kMaxResults = 30;
  _lastQuery = [text copy];
  NSMutableArray<VrstSearchHit*>* out = [NSMutableArray array];
  if (!_map) return out;
  const CFTimeInterval t = CACurrentMediaTime();
  std::optional<Vrst_latlon> near;
  if (_viewSet) near = _mapFrame.to_latlon(_view.center);
  const std::vector<Vrst_search_result> results = _map->search(text.UTF8String ?: "", near, kMaxResults);
  _log.record("search", [self now])
      .text("query", text.UTF8String ?: "")
      .count("results", results.size())
      .num("ms", (CACurrentMediaTime() - t) * 1000, 2);
  static NSString* const kKinds[] = {@"place", @"street", @"address", @"point"};
  for (const Vrst_search_result& r : results) {
    VrstSearchHit* h = [[VrstSearchHit alloc] init];
    h.title = @(r.title.c_str()) ?: @"";
    h.detail = @(r.detail.c_str()) ?: @"";
    h.kind = kKinds[static_cast<int>(r.kind)];
    h.lat = r.pos.lat;
    h.lon = r.pos.lon;
    h.metresPerPoint = r.metres_per_point;
    [out addObject:h];
  }
  return out;
}

/// Picked result: the camera goes there, north up, at the result's zoom, and a pin
/// marks it. Follow modes stop: the user looks elsewhere.
/// @param hit Result.
- (void)showHit:(VrstSearchHit*)hit {
  _log.record("ui", [self now])
      .text("event", "search_pick")
      .text("kind", hit.kind.UTF8String)
      .text("title", hit.title.UTF8String ?: "")
      .num("lat", hit.lat, 7)
      .num("lon", hit.lon, 7);
  [self setFollow:Vrst_follow::Off];
  [self setDestination:{hit.lat, hit.lon} title:hit.title detail:hit.detail];
  _pendingZoomLog = 0;
  _angleTarget = NAN;
  _view = _mapFrame.start_view(_pin, hit.metresPerPoint, [self pxPerPoint], [self fbWidth], [self fbHeight]);
  _view.angle = 0;
  [self redraw];
}

/// Removes the pin (and the route and start pin with it).
- (void)clearPin {
  _log.record("ui", [self now]).text("event", "search_clear_pin");
  [self clearRoutePins];
  [self forgetWayBack];
  [self redraw];
}

// --- pins and routes ---------------------------------------------------------------

/// Sets the destination pin and opens its card; a route shown before is dropped.
/// @param p Position.
/// @param title Card title (place name, "Dropped pin").
/// @param detail Card detail (address, coordinates).
- (void)setDestination:(Vrst_latlon)p title:(NSString*)title detail:(NSString*)detail {
  _pin = p;
  _hasPin = YES;
  _route.clear();
  _tracker.reset();
  _renderer.set_route({});
  _showingBack = NO;
  _card.title = title;
  _card.detail = detail;
  _card.startOffered = YES;
  _card.routeOffered = YES;
  _card.backOffered = !_back.empty();
  _card.backTitle = @"Way back";
  [self showCard:YES];
  [self redraw];
}

/// Shows or hides the pin card; the lower round buttons move above it.
/// @param show Show.
- (void)showCard:(BOOL)show {
  if (_card.hidden == !show) return;
  _card.hidden = !show;
  [NSLayoutConstraint deactivateConstraints:show ? _buttonsAboveBar : _buttonsAboveCard];
  [NSLayoutConstraint activateConstraints:show ? _buttonsAboveCard : _buttonsAboveBar];
}

/// Removes the pins, the route and the card.
- (void)clearRoutePins {
  _hasPin = NO;
  _hasStart = NO;
  _routeWhenFix = NO;
  _route.clear();
  _tracker.reset();
  _back.clear();  // in memory only: the saved way back stays (forgetWayBack removes it)
  _showingBack = NO;
  _renderer.set_route({});
  ++_routeRequest;  // a route still being computed is not shown
  [self showCard:NO];
}

/// Saves the way back of the shown region (kWayBackKey), so it survives closing the app.
- (void)saveWayBack {
  if (!_region) return;
  NSMutableData* pts = [NSMutableData dataWithCapacity:_back.size() * sizeof(Vrst_latlon)];
  for (const Vrst_latlon& p : _back) [pts appendBytes:&p length:sizeof p];
  [NSUserDefaults.standardUserDefaults setObject:@{@"points" : pts, @"summary" : _backSummary ?: @""}
                                          forKey:[kWayBackKey stringByAppendingString:_region.regionId]];
}

/// Removes the saved way back of the shown region.
- (void)forgetWayBack {
  _back.clear();
  if (_region) [NSUserDefaults.standardUserDefaults removeObjectForKey:[kWayBackKey stringByAppendingString:_region.regionId]];
}

/// Reads the saved way back of the shown region; when there is one, the card offers it.
- (void)loadWayBack {
  if (!_region) return;
  NSDictionary* saved = [NSUserDefaults.standardUserDefaults dictionaryForKey:[kWayBackKey stringByAppendingString:_region.regionId]];
  NSData* pts = [saved[@"points"] isKindOfClass:NSData.class] ? saved[@"points"] : nil;
  if (pts.length < 2 * sizeof(Vrst_latlon)) return;
  _back.resize(pts.length / sizeof(Vrst_latlon));
  [pts getBytes:_back.data() length:_back.size() * sizeof(Vrst_latlon)];
  _backSummary = [saved[@"summary"] isKindOfClass:NSString.class] ? saved[@"summary"] : @"";
  [self offerWayBack];
}

/// The card offers the saved way back (after the app or the region opens).
- (void)offerWayBack {
  if (!_card || _back.empty()) return;  // at launch the card is built after the first region opens
  _card.title = @"Way back saved";
  _card.detail = _backSummary;
  _card.startOffered = NO;
  _card.routeOffered = NO;
  _card.backOffered = YES;
  _card.backTitle = @"Way back";
  [self showCard:YES];
}

/// Way back button: draws the way back instead of the outbound route, or the outbound
/// route again ("There").
- (void)onWayBack {
  if (_back.empty()) return;
  const BOOL back = !_showingBack || _route.empty();
  _showingBack = back;
  _log.record("ui", [self now]).text("event", back ? "way_back_shown" : "way_there_shown");
  [self drawRouteLine:back ? _back : _route];
  _card.detail = back ? [@"Way back: " stringByAppendingString:_backSummary ?: @""] : (_thereSummary ?: @"");
  _card.backTitle = back && !_route.empty() ? @"There" : @"Way back";
}

/// Card line of a route: "12.4 km - 14 min (car)".
/// @param r Route.
/// @return Text.
- (NSString*)summaryOf:(const Vrst_route&)r {
  static const char* const kModes[] = {"car", "bike", "walk"};
  const int minutes = static_cast<int>(std::lround(r.time_s / 60));
  NSString* time = minutes < 60 ? [NSString stringWithFormat:@"%d min", minutes]
                                : [NSString stringWithFormat:@"%d h %02d", minutes / 60, minutes % 60];
  return [NSString stringWithFormat:@"%.1f km - %@ (%s)", r.length_m / 1000, time, kModes[static_cast<int>(_mode)]];
}

/// Draws a route line; the camera stays where it is.
/// @param pts Route points.
- (void)setRouteLine:(const std::vector<Vrst_latlon>&)pts {
  std::vector<Vrst_vec2d> world;
  world.reserve(pts.size());
  for (const Vrst_latlon& p : pts) world.push_back(_mapFrame.to_world(p));
  _renderer.set_route(std::move(world));
}

/// Draws a route line and fits it in the part of the screen above the card, north up.
/// @param pts Route points.
- (void)drawRouteLine:(const std::vector<Vrst_latlon>&)pts {
  [self setRouteLine:pts];
  if (pts.empty()) return;
  Vrst_vec2d lo{INFINITY, INFINITY}, hi{-INFINITY, -INFINITY};
  for (const Vrst_latlon& p : pts) {
    const Vrst_vec2d w = _mapFrame.to_world(p);
    lo = {std::min(lo.x, w.x), std::min(lo.y, w.y)};
    hi = {std::max(hi.x, w.x), std::max(hi.y, w.y)};
  }
  [self setFollow:Vrst_follow::Off];
  const double px = [self pxPerPoint];
  const double w = [self fbWidth], h = [self fbHeight];
  const double card = (_card.bounds.size.height + 24) * px, top = 60 * px;
  const double sx = (w * 0.85) / std::max(hi.x - lo.x, 1.0), sy = ((h - card - top) * 0.85) / std::max(hi.y - lo.y, 1.0);
  _view.scale = std::min({sx, sy, 2000.0});
  _view.angle = 0;
  _angleTarget = NAN;
  _view.center = {(lo.x + hi.x) / 2, (lo.y + hi.y) / 2 - (card - top) / 2 / _view.scale};
  [self redraw];
}

/// Long press of kHoldSeconds: a pin drops under the finger, its card opens and the
/// nearest road names it.
/// @param g Long-press recognizer.
- (void)onHold:(UILongPressGestureRecognizer*)g {
  if (g.state != UIGestureRecognizerStateBegan || !_viewSet) return;
  const CGPoint at = [g locationInView:self.view];
  const CGFloat s = [self pxPerPoint];
  const Vrst_latlon p = _mapFrame.to_latlon(screen_to_world(_view, [self fbWidth], [self fbHeight], at.x * s, at.y * s));
  [[[UIImpactFeedbackGenerator alloc] initWithStyle:UIImpactFeedbackStyleMedium] impactOccurred];
  _log.record("ui", [self now]).text("event", "drop_pin").num("lat", p.lat, 7).num("lon", p.lon, 7);
  [self setDestination:p title:@"Dropped pin" detail:[NSString stringWithFormat:@"%.5f, %.5f", p.lat, p.lon]];
  if (!_map) return;
  const Vrst_map_provider* map = _map.get();  // valid while the route queue runs (leaveRegion waits)
  const Vrst_travel_mode mode = _mode;
  const Vrst_uint64 request = _routeRequest;
  __weak VrstMapController* weak = self;
  dispatch_async(_routeQueue, ^{
    const std::optional<Vrst_road_at> road = map->road_at(p, mode);
    NSString* name = road && !road->name.empty() ? @(road->name.c_str()) : nil;
    dispatch_async(dispatch_get_main_queue(), ^{ [weak namePin:name request:request]; });
  });
}

/// Names the dropped pin after its nearest road, unless the pin changed meanwhile.
/// @param name Road name, or nil.
/// @param request _routeRequest when the name was asked.
- (void)namePin:(nullable NSString*)name request:(Vrst_uint64)request {
  if (name && request == _routeRequest && _hasPin) _card.title = name;
}

/// "Start here": the pin becomes the start of the next route (green); a new long press
/// sets the destination.
- (void)onStartHere {
  if (!_hasPin) return;
  _startPin = _pin;
  _hasStart = YES;
  _hasPin = NO;
  _route.clear();
  _renderer.set_route({});
  _log.record("ui", [self now]).text("event", "route_start_pin").num("lat", _startPin.lat, 7).num("lon", _startPin.lon, 7);
  _card.title = [@"Start: " stringByAppendingString:_card.title];
  _card.detail = @"Hold the map 1 s on the destination, then Route.";
  _card.startOffered = NO;
  [self redraw];
}

/// The travel mode switch: saved as the default; a route shown is laid again for it.
/// @param mode New mode.
- (void)onCardMode:(VrstCardMode)mode {
  _mode = static_cast<Vrst_travel_mode>(mode);
  [NSUserDefaults.standardUserDefaults setInteger:mode forKey:kTravelModeKey];
  _log.record("ui", [self now]).text("event", "travel_mode").count("mode", static_cast<Vrst_uint64>(mode));
  if (!_route.empty()) [self routeToPin];
}

/// Route button: from the start pin, or else from the GPS position (a replayed track
/// counts), to the destination pin, computed on the route queue.
- (void)routeToPin {
  if (!_hasPin || !_map) return;
  std::optional<Vrst_latlon> from;
  if (_hasStart) {
    from = _startPin;
  } else if (_hasFix) {
    from = [self predictedFixAhead:0];
  }
  if (!from) {
    _card.detail = @"GPS waiting - the route follows when it knows where you are, or set a start with Start here.";
    _routeWhenFix = YES;
    return;
  }
  _routeWhenFix = NO;
  const Vrst_travel_mode mode = _mode;
  if (!_map->can_route(mode)) {
    _card.detail = @"This map routes cars only - download it again for bike and walk.";
    return;
  }
  _card.detail = @"Routing...";
  const Vrst_uint64 request = ++_routeRequest;
  const Vrst_map_provider* map = _map.get();  // valid while the route queue runs (leaveRegion waits)
  const Vrst_latlon a = *from, b = _pin;
  const BOOL fromFix = !_hasStart;
  const std::optional<Vrst_motion> motion = fromFix ? [self motion] : std::nullopt;
  __weak VrstMapController* weak = self;
  dispatch_async(_routeQueue, ^{
    Vrst_route_pair r = map->route_pair(a, b, mode);  // the way back too, kept for later
    if (motion) r.there = map->route_moving(*motion, b, mode);  // driving: on in the direction of travel
    dispatch_async(dispatch_get_main_queue(), ^{ [weak routeFound:r request:request from:a fromFix:fromFix]; });
  });
}

/// A route was computed: drawn, fitted on screen above the card, summed up on the card;
/// its way back is kept and saved, not drawn (the card's Way back button).
/// @param pair Route and way back.
/// @param request Its request number; an older one than the newest is dropped.
/// @param from Its start.
/// @param fromFix It starts at the GPS position: followed for rerouting (_tracker).
- (void)routeFound:(const Vrst_route_pair&)pair request:(Vrst_uint64)request from:(Vrst_latlon)from fromFix:(BOOL)fromFix {
  const Vrst_route& r = pair.there;
  const Vrst_route& b = pair.back;
  static const char* const kModes[] = {"car", "bike", "walk"};
  const char* mode = kModes[static_cast<int>(_mode)];
  Vrst_log_record rec = _log.record("route", [self now]);
  rec.text("mode", mode)
      .num("from_lat", from.lat, 6)
      .num("from_lon", from.lon, 6)
      .num("to_lat", _pin.lat, 6)
      .num("to_lon", _pin.lon, 6)
      .flag("found", r.found)
      .num("km", r.length_m / 1000, 2)
      .num("min", r.time_s / 60, 1)
      .count("settled", r.settled)
      .num("ms", r.ms, 1)
      .flag("stale", request != _routeRequest)
      .flag("back_found", b.found)
      .num("back_km", b.length_m / 1000, 2)
      .num("back_min", b.time_s / 60, 1)
      .num("back_shared", b.length_m > 0 ? b.shared_m / b.length_m : 0.0, 2)
      .num("back_ms", b.ms, 1);
  add_situation(rec, r);
  if (!r.found) rec.text("error", r.error);
  if (request != _routeRequest || !_hasPin) return;
  if (!r.found) {
    _card.detail = [NSString stringWithFormat:@"No route: %s.", r.error.c_str()];
    return;
  }
  _route = r.points;
  if (fromFix) {
    _tracker.emplace(_route, _mode);
  } else {
    _tracker.reset();
  }
  _showingBack = NO;
  _thereSummary = [self summaryOf:r];
  _card.detail = _thereSummary;
  if (b.found) {  // replaces the way back saved before
    _back = b.points;
    _backSummary = [self summaryOf:b];
    [self saveWayBack];
  } else {
    [self forgetWayBack];
  }
  _card.backOffered = !_back.empty();
  _card.backTitle = @"Way back";
  [self drawRouteLine:_route];
}

/// The direction of travel: the GPS course while moving, held kCourseHoldSeconds after
/// the last one (a stop at a light keeps the arrow).
/// @return Degrees clockwise from north, or nullopt when unknown.
- (std::optional<double>)heading {
  if (!_hasCourse || [self now] - _courseAt > kCourseHoldSeconds) return std::nullopt;
  return _course;
}

/// How the car moves, for a route from here (Vrst_map_provider::route_moving()): only a
/// car that is moving with a known direction.
/// @return Position, heading and real speed; nullopt otherwise.
- (std::optional<Vrst_motion>)motion {
  const std::optional<double> h = [self heading];
  if (_mode != Vrst_travel_mode::Car || !_hasFix || !h || _travelKmh < kMovingKmh) return std::nullopt;
  return Vrst_motion{[self predictedFixAhead:0], *h, _travelKmh};
}

/// Measures the GPS position (or the replayed track) against the shown route; off it for
/// long enough (Vrst_route_tracker), a new route is laid from here. Not while the way
/// back is shown.
- (void)checkRoute {
  if (!_tracker || _showingBack || !_hasFix || !_hasPin) return;
  const double t = [self now];
  const std::optional<double> course = _travelKmh >= kMovingKmh ? [self heading] : std::nullopt;
  const Vrst_route_check c = _tracker->update(_fix, _fixAccuracy, t, course);
  if (t - _roadLineAt >= 1) {  // the situation the reroute rules would read, once a second
    _roadLineAt = t;
    const std::optional<Vrst_motion> motion = [self motion];
    _roadLine = motion && _map ? situation_line(_map->situation(*motion, _mode)) : nil;
  }
  if (!c.off_route) return;
  const BOOL reroute = t - _rerouteAt >= kRerouteGap;
  _log.record("route_check", t)
      .text("event", "off_route")
      .flag("wrong_way", c.wrong_way)
      .num("off_m", c.off_m, 1)
      .num("left_km", c.left_m / 1000, 2)
      .num("accuracy", _fixAccuracy, 1)
      .num("lat", _fix.lat, 6)
      .num("lon", _fix.lon, 6)
      .flag("reroute", reroute);
  if (reroute) [self rerouteFrom:_fix];
}

/// Lays a new route from a position to the destination pin on the route queue, without
/// moving the camera; the way back of the trip stays as it is.
/// @param a Position.
- (void)rerouteFrom:(Vrst_latlon)a {
  if (!_hasPin || !_map) return;
  _rerouteAt = [self now];
  _card.detail = @"Off route - rerouting...";
  const Vrst_uint64 request = ++_routeRequest;
  const Vrst_map_provider* map = _map.get();  // valid while the route queue runs (leaveRegion waits)
  const Vrst_latlon b = _pin;
  const Vrst_travel_mode mode = _mode;
  const std::optional<Vrst_motion> motion = [self motion];
  __weak VrstMapController* weak = self;
  dispatch_async(_routeQueue, ^{
    const Vrst_route r = motion ? map->route_moving(*motion, b, mode) : map->route(a, b, mode);
    dispatch_async(dispatch_get_main_queue(), ^{ [weak rerouteFound:r request:request from:a]; });
  });
}

/// A reroute was computed: it replaces the shown route and its card line; the camera and
/// the follow mode stay. None found: the old line stays and the card says so.
/// @param r New route.
/// @param request Its request number; an older one than the newest is dropped.
/// @param from Its start.
- (void)rerouteFound:(const Vrst_route&)r request:(Vrst_uint64)request from:(Vrst_latlon)from {
  static const char* const kModes[] = {"car", "bike", "walk"};
  Vrst_log_record rec = _log.record("route", [self now]);
  rec.text("mode", kModes[static_cast<int>(_mode)])
      .flag("reroute", true)
      .num("from_lat", from.lat, 6)
      .num("from_lon", from.lon, 6)
      .num("to_lat", _pin.lat, 6)
      .num("to_lon", _pin.lon, 6)
      .flag("found", r.found)
      .num("km", r.length_m / 1000, 2)
      .num("min", r.time_s / 60, 1)
      .count("settled", r.settled)
      .num("ms", r.ms, 1)
      .flag("stale", request != _routeRequest);
  add_situation(rec, r);
  if (!r.found) rec.text("error", r.error);
  if (request != _routeRequest || !_hasPin) return;
  if (!r.found) {
    _card.detail = [NSString stringWithFormat:@"Off route - no route from here: %s.", r.error.c_str()];
    return;
  }
  _route = r.points;
  _tracker.emplace(_route, _mode);
  _thereSummary = [self summaryOf:r];
  _card.detail = _thereSummary;
  [self setRouteLine:_route];
  [self redraw];
}

/// `--download <id>[,<id>...]`: queues those Geofabrik extracts as one region, like the
/// catalog screen does.
- (void)queueLaunchDownload {
  _launchCatalog = [[VrstCatalog alloc] init];
  NSArray<NSString*>* ids = [_launchDownload componentsSeparatedByString:@","];
  __weak VrstMapController* weak = self;
  VrstCatalog* catalog = _launchCatalog;
  VrstDownloadManager* downloads = _downloads;
  [catalog loadInto:_store.root
         completion:^(NSString* error) {
           NSMutableArray<VrstExtract*>* extracts = [NSMutableArray array];
           NSMutableArray<NSString*>* names = [NSMutableArray array];
           NSMutableArray<NSString*>* queue = [NSMutableArray arrayWithObject:@""];
           while (!error && queue.count) {  // every level of the list
             NSString* parent = queue.firstObject;
             [queue removeObjectAtIndex:0];
             for (NSDictionary* d in [catalog childrenOf:parent]) {
               [queue addObject:d[@"id"]];
               if (![ids containsObject:d[@"id"]]) continue;
               VrstExtract* e = [[VrstExtract alloc] init];
               e.extractId = d[@"id"];
               e.name = d[@"name"];
               e.pbfUrl = d[@"pbf"];
               e.polyUrl = d[@"poly"];
               [extracts addObject:e];
               [names addObject:d[@"name"]];
             }
           }
           [weak logRecord:@"region" fields:@{@"event" : @"launch_download", @"ids" : weak ? [ids componentsJoinedByString:@","] : @"",
                                               @"found" : @(extracts.count), @"error" : error ?: @""}];
           if (extracts.count) [downloads addRegion:[names componentsJoinedByString:@" + "] extracts:extracts];
         }];
}

/// A region was made on the phone: shown at once when no map is open.
/// @param regionId Region folder name.
- (void)regionReady:(NSString*)regionId {
  VrstRegion* r = [_store regionWithId:regionId];
  [_debug showGesture:[NSString stringWithFormat:@"MAP READY %@", r.name ?: regionId]];
  if (!_region && r) [self openRegion:r];
}

/// Download manager changed: the Maps item shows the progress of the running job.
- (void)downloadsChanged {
  const double f = [_downloads activeFraction];
  _mapsItem.title = f < 0 ? @"Maps" : [NSString stringWithFormat:@"Maps %.0f%%", 100 * f];
}

/// Writes a log record from Objective-C values: numbers as numbers (booleans as flags),
/// everything else as text.
/// @param type Record type.
/// @param fields Fields.
- (void)logRecord:(NSString*)type fields:(NSDictionary<NSString*, id>*)fields {
  Vrst_log_record r = _log.record(type.UTF8String, [self now]);
  for (NSString* k in [fields.allKeys sortedArrayUsingSelector:@selector(compare:)]) {
    id v = fields[k];
    if ([v isKindOfClass:NSNumber.class]) {
      NSNumber* n = v;
      if (strcmp(n.objCType, @encode(BOOL)) == 0 || strcmp(n.objCType, "c") == 0) {
        r.flag(k.UTF8String, n.boolValue);
      } else {
        r.num(k.UTF8String, n.doubleValue, 1);
      }
    } else {
      r.text(k.UTF8String, [v description].UTF8String ?: "");
    }
  }
}

/// Maps screen: a region is about to be deleted; the shown one is closed first, since
/// its files are open.
/// @param regionId Region folder name.
- (void)releaseRegion:(NSString*)regionId {
  if ([regionId isEqualToString:_region.regionId ?: @""]) [self openRegion:nil];
}

/// Maps screen: a region was deleted. With no map open any more, another region on the
/// phone opens (or none is left: the grid only).
/// @param regionId Region folder name.
- (void)regionDeleted:(NSString*)regionId {
  [NSUserDefaults.standardUserDefaults removeObjectForKey:[kWayBackKey stringByAppendingString:regionId]];
  _log.record("region", [self now])
      .text("event", "deleted")
      .text("id", regionId.UTF8String)
      .flag("ok", [_store regionWithId:regionId] == nil);
  if (!_region) [self openRegion:[self startRegion]];
}

/// With no map on the phone, the Maps screen opens by itself once, after launch.
/// @param animated Animated appearance.
- (void)viewDidAppear:(BOOL)animated {
  [super viewDidAppear:animated];
  if (!_region && !_mapsOffered && _glReady && !_launchScenario) {
    _mapsOffered = YES;
    [self onMaps];
  }
}

/// Seconds since launch: the `t` of the log and of the overlay clock.
/// @return Seconds.
- (double)now {
  return CACurrentMediaTime() - _t0;
}

/// Opens the session log in Documents/logs (or the `--log-dir <dir>` launch argument, which
/// lets a Simulator run write straight into a Mac folder) and writes the launch record;
/// listens for memory warnings, background / foreground and thermal state changes.
- (void)openLog {
  NSString* docs = NSSearchPathForDirectoriesInDomains(NSDocumentDirectory, NSUserDomainMask, YES).firstObject;
  NSString* dir = [docs stringByAppendingPathComponent:@"logs"];
  NSArray<NSString*>* args = NSProcessInfo.processInfo.arguments;
  const NSUInteger at = [args indexOfObject:@"--log-dir"];
  if (at != NSNotFound && at + 1 < args.count) dir = args[at + 1];
  try {
    _log.open(std::string(dir.UTF8String), kKeepSessions);
  } catch (const std::exception& e) {
    NSLog(@"verst: session log off: %s", e.what());  // the app works without it
    return;
  }
  utsname u{};
  uname(&u);
  NSDictionary* info = NSBundle.mainBundle.infoDictionary;
  const CGSize screen = UIScreen.mainScreen.nativeBounds.size;
  _log.record("system", 0)
      .text("event", "launch")
      .text("device", u.machine)
      .text("ios", UIDevice.currentDevice.systemVersion.UTF8String)
      .text("app", [info[@"CFBundleShortVersionString"] UTF8String] ?: "")
      .text("build", [info[@"CFBundleVersion"] UTF8String] ?: "")
      .num("screen_w", screen.width, 0)
      .num("screen_h", screen.height, 0)
      .num("scale", UIScreen.mainScreen.scale, 1)
      .num("max_fps", static_cast<double>(UIScreen.mainScreen.maximumFramesPerSecond), 0)
      .num("thermal", static_cast<double>(NSProcessInfo.processInfo.thermalState), 0)
      .text("config", kBuildConfig)
      .text("arch", kArch);
  NSNotificationCenter* nc = NSNotificationCenter.defaultCenter;
  __weak VrstMapController* weak = self;
  [nc addObserverForName:UIApplicationDidEnterBackgroundNotification object:nil queue:nil
              usingBlock:^(NSNotification*) {
                [weak logSystem:"background"];
                [weak backgroundDownloads];
                [weak stopRecording];  // iOS may end the app in the background: keep what was recorded
              }];
  [nc addObserverForName:UIApplicationWillEnterForegroundNotification object:nil queue:nil
              usingBlock:^(NSNotification*) {
                [weak logSystem:"foreground"];
                [weak updateIdleTimer];
                [weak foregroundDownloads];
              }];
  [nc addObserverForName:NSProcessInfoThermalStateDidChangeNotification object:nil queue:NSOperationQueue.mainQueue
              usingBlock:^(NSNotification*) { [weak logSystem:"thermal"]; }];
}

/// The app goes to the background: downloads pause, a conversion stops (both continue
/// when the app is back).
- (void)backgroundDownloads {
  [_downloads background];
}

/// The app is back: continues the downloads and conversions.
- (void)foregroundDownloads {
  [_downloads foreground];
}

/// Keeps the screen on while a map is open or a test scenario plays: the map is
/// watched, often without touching the screen, so iOS must not dim and lock it.
- (void)updateIdleTimer {
  UIApplication.sharedApplication.idleTimerDisabled = _region != nil || (_scenario && _scenario->running());
}

/// Logs a system event and writes the log to the file at once (the app may be
/// suspended right after going to the background).
/// @param event Event name.
- (void)logSystem:(const char*)event {
  _log.record("system", [self now])
      .text("event", event)
      .num("thermal", static_cast<double>(NSProcessInfo.processInfo.thermalState), 0);
  _log.flush();
}

/// Memory warning from iOS: logged, nothing else changes yet.
- (void)didReceiveMemoryWarning {
  [super didReceiveMemoryWarning];
  [self logSystem:"memory_warning"];
}

/// Releases the GL objects while the context is still alive.
- (void)dealloc {
  _map.reset();  // stop the map workers
  if (_glReady) {
    [EAGLContext setCurrentContext:_context];
    _renderer.destroy();
    _tiles.destroy();
  }
}

/// Light status bar text on the dark map.
- (UIStatusBarStyle)preferredStatusBarStyle {
  return UIStatusBarStyleLightContent;
}

/// Reads `--center <lat> <lon>` and `--mpp <metres>` from the launch arguments.
- (void)parseArguments {
  NSArray<NSString*>* a = NSProcessInfo.processInfo.arguments;
  for (NSUInteger i = 1; i < a.count; ++i) {
    if ([a[i] isEqualToString:@"--center"] && i + 2 < a.count) {
      const double lat = a[i + 1].doubleValue, lon = a[i + 2].doubleValue;
      if (std::abs(lat) <= 90 && std::abs(lon) <= 180)
        _startCenter = {lat, lon};
      _launchView = YES;
      i += 2;
    } else if ([a[i] isEqualToString:@"--gpx"] && i + 1 < a.count) {
      _launchGpx = a[i + 1];
      ++i;
    } else if ([a[i] isEqualToString:@"--speed"] && i + 1 < a.count) {
      if (a[i + 1].doubleValue > 0) _trackSpeed = a[i + 1].doubleValue;
      ++i;
    } else if ([a[i] isEqualToString:@"--record"] && i + 1 < a.count) {
      _launchRecordSeconds = std::max(0.0, a[i + 1].doubleValue);
      ++i;
    } else if ([a[i] isEqualToString:@"--stuck-ms"] && i + 1 < a.count) {
      if (a[i + 1].doubleValue > 0) _stuckMs = a[i + 1].doubleValue;
      ++i;
    } else if ([a[i] isEqualToString:@"--follow"] && i + 1 < a.count) {
      _launchFollow = [a[i + 1] isEqualToString:@"heading"] ? Vrst_follow::Heading : Vrst_follow::Follow;
      ++i;
    } else if ([a[i] isEqualToString:@"--download"] && i + 1 < a.count) {
      _launchDownload = a[i + 1];
      ++i;
    } else if ([a[i] isEqualToString:@"--import-region"] && i + 1 < a.count) {
      if (!_importFolders) _importFolders = [NSMutableArray array];
      [_importFolders addObject:a[i + 1]];
      ++i;
    } else if ([a[i] isEqualToString:@"--search"] && i + 1 < a.count) {
      _launchSearch = a[i + 1];
      ++i;
    } else if ([a[i] isEqualToString:@"--share"] && i + 1 < a.count) {
      _pendingShare = a[i + 1];  // as if shared from Google Maps (verst://share)
      ++i;
    } else if ([a[i] isEqualToString:@"--search-pick"] && i + 1 < a.count) {
      _launchSearchPick = a[i + 1];
      ++i;
    } else if ([a[i] isEqualToString:@"--console"]) {
      _launchConsole = YES;
    } else if ([a[i] isEqualToString:@"--scenario"] && i + 1 < a.count) {
      _launchScenario = a[i + 1];
      ++i;
    } else if ([a[i] isEqualToString:@"--mpp"] && i + 1 < a.count) {
      if (a[i + 1].doubleValue > 0) _startMpp = a[i + 1].doubleValue;
      _launchView = YES;
      ++i;
    }
  }
}

// --- drawing -----------------------------------------------------------------

/// Framebuffer pixels per view point (3 on most iPhones).
- (CGFloat)pxPerPoint {
  return self.view.contentScaleFactor;
}

/// Drawable width in framebuffer pixels.
- (int)fbWidth {
  return std::max(1, int(((GLKView*)self.view).drawableWidth));
}

/// Drawable height in framebuffer pixels.
- (int)fbHeight {
  return std::max(1, int(((GLKView*)self.view).drawableHeight));
}

/// Asks for one redraw.
- (void)redraw {
  if (_queuedAt == 0) _queuedAt = CACurrentMediaTime();
  [self.view setNeedsDisplay];
}

/// Redraws after rotation or any other size change. Only then: a layout pass also runs
/// whenever a label text changes, and redrawing for it made every frame ask for the next.
- (void)viewDidLayoutSubviews {
  [super viewDidLayoutSubviews];
  const CGSize size = self.view.bounds.size;
  if (CGSizeEqualToSize(size, _laidOutSize)) return;
  _laidOutSize = size;
  [self redraw];
}

/// GLKView draw callback: sets the start view on the first frame, then draws.
/// @param view The GLKView, with its framebuffer bound.
/// @param rect Dirty rectangle; the whole map is always redrawn.
- (void)glkView:(GLKView*)view drawInRect:(CGRect)rect {
  (void)rect;
  const CFTimeInterval drawStart = CACurrentMediaTime();
  if (!_glReady) {
    glClearColor(kBackground[0], kBackground[1], kBackground[2], 1.0f);
    glClear(GL_COLOR_BUFFER_BIT);
    return;
  }
  const int w = int(view.drawableWidth), h = int(view.drawableHeight);
  if (!_viewSet && w > 0 && h > 0) {
    _initialScale = _mapFrame.fit_scale(w, h);
    [self resetView];
    _viewSet = YES;
  }
  const CGFloat px = [self pxPerPoint];
  CFTimeInterval mark = drawStart;
  // Milliseconds since the previous phase, for the "frame" record.
  const auto phase = [&mark] {
    const CFTimeInterval now = CACurrentMediaTime();
    const double ms = (now - mark) * 1000;
    mark = now;
    return ms;
  };
  Vrst_tile_frame tf;
  std::vector<Vrst_uint64> keys;
  if (_map) {
    keys = select_tiles(_tiles, *_map, _mapFrame, _view, w, h, ++_frame, kTileBudget, tf);
    _mapStatus = _map->status();
  } else {
    _mapStatus = {};
    _mapStatus.settled = true;  // nothing to load
  }
  const double select_ms = phase();
  _opt.point_px = Vrst_float32(2.5 * px);
  _opt.px_ratio = px;
  _tiles.draw(_view, w, h, keys, _mapFrame.ground_metres_per_point(_view, px), _opt);
  const Vrst_vec2d abs_center{_mapFrame.center().x + _view.center.x, _mapFrame.center().y + _view.center.y};
  _renderer.draw_region(_view, w, h, _mapFrame.center(), std::cos(inverse_mercator(abs_center).lat * kPi / 180));
  [self drawTrackWidth:w height:h];
  _renderer.draw_route(_view, w, h, Vrst_float32(6 * px));
  if (_hasStart) _renderer.draw_pin(_view, w, h, _mapFrame.to_world(_startPin), Vrst_float32(22 * px), 0.15f, 0.75f, 0.30f);
  if (_hasPin) _renderer.draw_pin(_view, w, h, _mapFrame.to_world(_pin), Vrst_float32(22 * px));
  const double tiles_ms = phase();
  if (_hasFix)
    _renderer.draw_position(_view, w, h, _mapFrame.to_world([self predictedFixAhead:0]), Vrst_float32(16 * px), [self heading]);
  const double position_ms = phase();
  if (_showLabels)
    _renderer.draw_labels(_labels.layout(_view, w, h, [self pxPerPoint], _atlas), w, h,
                          Vrst_float32(2.0 * [self pxPerPoint]));
  const double labels_ms = phase();
  [self updateStats];
  const Vrst_uint64 uploaded = _tiles.uploaded();
  [_debug frameDrawnInMs:(CACurrentMediaTime() - drawStart) * 1000
                 visible:tf.visible
                 missing:tf.missing
                building:_mapStatus.queued + _mapStatus.working
             uploadBytes:static_cast<NSUInteger>(uploaded - _lastUploaded)];
  const double stats_ms = phase();
  // Keep drawing while tiles are loading so they appear as soon as they are built;
  // otherwise draw only on demand.
  self.paused = _mapStatus.settled;
  if (_launchScenario) {
    NSString* name = _launchScenario;
    _launchScenario = nil;
    [self startScenario:name];
  }
  if (_launchConsole) {
    _launchConsole = NO;
    [self onConsole];
  }
  if (_launchSearchPick) {
    NSArray<VrstSearchHit*>* hits = [self searchFor:_launchSearchPick];
    _launchSearchPick = nil;
    if (hits.count) [self showHit:hits.firstObject];
  }
  if (_launchSearch) {
    _lastQuery = _launchSearch;
    _launchSearch = nil;
    [self onSearch];
  }
  if (_pendingShare) {
    NSString* text = _pendingShare;
    _pendingShare = nil;
    NSArray<VrstSearchHit*>* hits = [self searchFor:text];
    if (hits.count) {
      [self showHit:hits.firstObject];
      [self routeToPin];  // a shared point starts route mode: it is the destination
    } else {
      _lastQuery = text;
      [self onSearch];
    }
  }
  if (_launchFollow != Vrst_follow::Off) {
    [self setFollow:_launchFollow];
    _launchFollow = Vrst_follow::Off;
  }
  if (_launchRecordSeconds > 0) {
    [self startRecording];
    _recordStopAt = [self now] + _launchRecordSeconds;
    _launchRecordSeconds = 0;
  }
  [self logFrame:tf
         start:drawStart
        phases:{select_ms, tiles_ms, position_ms, labels_ms, stats_ms}
      uploaded:uploaded - _lastUploaded];
  _lastUploaded = uploaded;
}

/// Writes the "frame" record and one "tile" record per uploaded piece.
/// @param tf What select_tiles() did.
/// @param start CACurrentMediaTime() when the draw callback began.
/// @param ms Phase times: tile select + uploads, tile draw, position, labels, stats.
/// @param bytes Tile bytes uploaded in this frame.
- (void)logFrame:(const Vrst_tile_frame&)tf
           start:(CFTimeInterval)start
          phases:(std::array<double, 5>)ms
        uploaded:(Vrst_uint64)bytes {
  const CFTimeInterval end = CACurrentMediaTime();
  double upload_ms = 0;
  for (const Vrst_tile_upload& u : tf.uploads) upload_ms += u.upload_ms;
  {
    Vrst_log_record r = _log.record("frame", end - _t0);
    r.count("n", _frame)
        .num("start", start - _t0, 4)
        .num("ms", (end - start) * 1000, 2)
        .num("select_ms", ms[0], 2)
        .num("tiles_ms", ms[1], 2)
        .num("position_ms", ms[2], 2)
        .num("labels_ms", ms[3], 2)
        .num("stats_ms", ms[4], 2)
        .num("upload_ms", upload_ms, 2)
        .count("uploads", tf.uploads.size())
        .count("upload_bytes", bytes)
        .count("evicted", tf.evicted)
        .num("evict_ms", tf.evict_ms, 2)
        .count("visible", tf.visible)
        .count("missing", tf.missing)
        .count("fallback", tf.fallback)
        .count("building", _mapStatus.queued + _mapStatus.working)
        .count("cached", _tiles.size())
        .count("draw_calls", static_cast<Vrst_uint64>(_tiles.draw_calls()))
        .count("labels", _showLabels ? _labels.placed() : 0)
        .num("scale", _view.scale, 6)
        .num("angle", _view.angle, 4)
        .num("cx", _view.center.x, 1)
        .num("cy", _view.center.y, 1)
        .flag("continuous", !self.paused);
    if (_scenario && _scenario->running()) r.count("step", _scenario->step_index());
    if (_queuedAt > 0) r.num("queued", _queuedAt - _t0, 4);
    if (_lastTouchAt > 0) r.num("touch", _lastTouchAt - _t0, 4);
    if (_lastMoveAt > 0) r.num("move", _lastMoveAt - _t0, 4);
    if (_trackPlaying) r.num("track_t", _trackTime, 1);
    if (_hasFix && _follow != Vrst_follow::Off && _viewSet) {
      // Where the dot is drawn against where follow mode keeps it, in points.
      const int w = [self fbWidth], h = [self fbHeight];
      const Vrst_vec2d s = world_to_screen(_view, w, h, _mapFrame.to_world([self predictedFixAhead:0]));
      const double pt = [self pxPerPoint];
      r.num("dot_dx", (s.x - w / 2.0) / pt, 1).num("dot_dy", (s.y - h * [self followDotY]) / pt, 1);
    }
  }  // the frame record is appended here, before its tiles
  _queuedAt = 0;
  for (const Vrst_tile_upload& u : tf.uploads)
    _log.record("tile", end - _t0)
        .text("piece", _map->piece_name(u.key))
        .count("bytes", u.bytes)
        .num("build_ms", u.build_ms, 2)
        .count("worker", static_cast<Vrst_uint64>(u.worker))
        .num("upload_ms", u.upload_ms, 2);
}

/// Start view: _startCenter at _startMpp turned by _startAngle, or the whole map when
/// _startMpp is 0 or the point is outside the data.
- (void)resetView {
  if (_startMpp <= 0) {
    [self fitView];
    return;
  }
  _view = _mapFrame.start_view(_startCenter, _startMpp, [self pxPerPoint], [self fbWidth], [self fbHeight]);
  _view.angle = _startAngle;
}

/// Whole map, no rotation.
- (void)fitView {
  _view = {{0, 0}, _mapFrame.fit_scale([self fbWidth], [self fbHeight]), 0};
}

// --- overlay -------------------------------------------------------------------

/// Stats label at the top and toolbar at the bottom, both inside the safe area.
- (void)buildOverlay {
  _debug = [[VrstDebugOverlay alloc] initWithFrame:self.view.bounds];
  _debug.translatesAutoresizingMaskIntoConstraints = NO;
  _debug.startTime = _t0;
  __weak VrstMapController* weak = self;
  _debug.touchHandler = ^(UITouch* t, NSUInteger finger, BOOL ended) { [weak logTouch:t finger:finger ended:ended]; };
  _debug.tickHandler = ^(CFTimeInterval now, double gapMs) { [weak onTick:now gap:gapMs]; };
  [self.view addSubview:_debug];

  _stats = [[UILabel alloc] init];
  _stats.translatesAutoresizingMaskIntoConstraints = NO;
  _stats.numberOfLines = 0;
  _stats.font = [UIFont monospacedSystemFontOfSize:11 weight:UIFontWeightRegular];
  _stats.textColor = UIColor.whiteColor;
  _stats.backgroundColor = [UIColor colorWithWhite:0 alpha:0.45];
  _stats.layer.cornerRadius = 6;
  _stats.layer.masksToBounds = YES;
  [self.view addSubview:_stats];
  _stats.userInteractionEnabled = YES;
  [_stats addGestureRecognizer:[[UITapGestureRecognizer alloc] initWithTarget:self action:@selector(onStatsTap)]];

  UIToolbar* bar = [[UIToolbar alloc] init];
  bar.translatesAutoresizingMaskIntoConstraints = NO;
  bar.barStyle = UIBarStyleBlack;
  bar.translucent = YES;
  bar.tintColor = UIColor.whiteColor;
  UIBarButtonItem* fit = [[UIBarButtonItem alloc] initWithTitle:@"Fit" style:UIBarButtonItemStylePlain
                                                         target:self action:@selector(onFit)];
  UIBarButtonItem* start = [[UIBarButtonItem alloc] initWithTitle:@"Start" style:UIBarButtonItemStylePlain
                                                           target:self action:@selector(onStart)];
  _roadsItem = [[UIBarButtonItem alloc] initWithTitle:@"Roads" menu:[self roadsMenu]];
  UIBarButtonItem* maps = [[UIBarButtonItem alloc] initWithTitle:@"Maps" style:UIBarButtonItemStylePlain
                                                          target:self action:@selector(onMaps)];
  _mapsItem = maps;
  _namesItem = [[UIBarButtonItem alloc] initWithTitle:@"Names" style:UIBarButtonItemStylePlain
                                               target:self action:@selector(onNames)];
  UIBarButtonItem* log = [[UIBarButtonItem alloc] initWithTitle:@"Log" style:UIBarButtonItemStylePlain
                                                         target:self action:@selector(onConsole)];
  log.tintColor = UIColor.systemOrangeColor;
  UIBarButtonItem* flex = [[UIBarButtonItem alloc] initWithBarButtonSystemItem:UIBarButtonSystemItemFlexibleSpace
                                                                        target:nil action:nil];
  bar.items = @[ fit, flex, start, flex, _roadsItem, flex, maps, flex, _namesItem, flex, log ];
  // Seven titles do not fit a 390 pt wide phone at the default 17 pt.
  NSDictionary* small = @{NSFontAttributeName : [UIFont systemFontOfSize:15]};
  for (UIBarButtonItem* item in bar.items) {
    [item setTitleTextAttributes:small forState:UIControlStateNormal];
    [item setTitleTextAttributes:small forState:UIControlStateHighlighted];
  }
  [self.view addSubview:bar];

  UIButton* locate = [self roundButton:@"location" color:UIColor.systemBlueColor action:@selector(onLocate)];
  _locateButton = locate;
  _boxesButton = [self roundButton:@"eye" color:UIColor.whiteColor action:@selector(onBoxes)];
  _searchButton = [self roundButton:@"magnifyingglass" color:UIColor.whiteColor action:@selector(onSearch)];
  _card = [[VrstPinCard alloc] initWithFrame:CGRectZero];
  _card.translatesAutoresizingMaskIntoConstraints = NO;
  _card.mode = static_cast<VrstCardMode>(_mode);
  _card.routeHandler = ^{ [weak routeToPin]; };
  _card.startHandler = ^{ [weak onStartHere]; };
  _card.backHandler = ^{ [weak onWayBack]; };
  _card.closeHandler = ^{ [weak clearPin]; };
  _card.modeHandler = ^(VrstCardMode m) { [weak onCardMode:m]; };
  [self.view addSubview:_card];
  UIButton* zoomOut = [self roundButton:@"minus" color:UIColor.whiteColor action:@selector(onZoomOut)];
  UIButton* zoomIn = [self roundButton:@"plus" color:UIColor.whiteColor action:@selector(onZoomIn)];
  _recordButton = [self roundButton:@"record.circle" color:UIColor.systemRedColor action:@selector(onRecordButton)];
  _playButton = [self roundButton:@"play.fill" color:UIColor.systemGreenColor action:@selector(onPlayButton)];

  // Map: the provider's work. User: what the user did. Events: all but the per-frame
  // and per-touch records. All: everything.
  _console.filters = @[
    [VrstConsoleFilter filterNamed:@"Map" only:[NSSet setWithArray:@[ @"build", @"queue", @"load", @"map", @"error" ]]],
    [VrstConsoleFilter filterNamed:@"User" only:[NSSet setWithArray:@[ @"touch", @"gesture", @"ui", @"search", @"share", @"route" ]]],
    [VrstConsoleFilter filterNamed:@"Events" except:[NSSet setWithArray:@[ @"frame", @"tile", @"touch", @"queue" ]]],
    [VrstConsoleFilter filterNamed:@"All" except:[NSSet set]],
  ];
  _console.closeHandler = ^{ [weak onConsoleClosed]; };

  UILayoutGuide* safe = self.view.safeAreaLayoutGuide;
  _buttonsAboveBar = @[ [locate.bottomAnchor constraintEqualToAnchor:bar.topAnchor constant:-12],
                        [zoomOut.bottomAnchor constraintEqualToAnchor:bar.topAnchor constant:-12] ];
  _buttonsAboveCard = @[ [locate.bottomAnchor constraintEqualToAnchor:_card.topAnchor constant:-12],
                         [zoomOut.bottomAnchor constraintEqualToAnchor:_card.topAnchor constant:-12] ];
  [NSLayoutConstraint activateConstraints:_buttonsAboveBar];
  [NSLayoutConstraint activateConstraints:@[
    [_stats.topAnchor constraintEqualToAnchor:safe.topAnchor constant:6],
    [_stats.leadingAnchor constraintEqualToAnchor:safe.leadingAnchor constant:8],
    [_debug.topAnchor constraintEqualToAnchor:self.view.topAnchor],
    [_debug.bottomAnchor constraintEqualToAnchor:self.view.bottomAnchor],
    [_debug.leadingAnchor constraintEqualToAnchor:self.view.leadingAnchor],
    [_debug.trailingAnchor constraintEqualToAnchor:self.view.trailingAnchor],
    [_debug.panel.topAnchor constraintEqualToAnchor:_stats.bottomAnchor constant:6],
    [_debug.panel.leadingAnchor constraintEqualToAnchor:_stats.leadingAnchor],
    [bar.leadingAnchor constraintEqualToAnchor:self.view.leadingAnchor],
    [bar.trailingAnchor constraintEqualToAnchor:self.view.trailingAnchor],
    [bar.bottomAnchor constraintEqualToAnchor:safe.bottomAnchor],
    [locate.trailingAnchor constraintEqualToAnchor:safe.trailingAnchor constant:-12],
    [_boxesButton.trailingAnchor constraintEqualToAnchor:safe.trailingAnchor constant:-12],
    [_boxesButton.topAnchor constraintEqualToAnchor:safe.topAnchor constant:6],
    [_searchButton.trailingAnchor constraintEqualToAnchor:_boxesButton.trailingAnchor],
    [_searchButton.topAnchor constraintEqualToAnchor:_boxesButton.bottomAnchor constant:12],
    [zoomOut.leadingAnchor constraintEqualToAnchor:safe.leadingAnchor constant:12],
    [_card.leadingAnchor constraintEqualToAnchor:safe.leadingAnchor constant:8],
    [_card.trailingAnchor constraintEqualToAnchor:safe.trailingAnchor constant:-8],
    [_card.bottomAnchor constraintEqualToAnchor:bar.topAnchor constant:-8],
    [zoomIn.leadingAnchor constraintEqualToAnchor:zoomOut.leadingAnchor],
    [zoomIn.bottomAnchor constraintEqualToAnchor:zoomOut.topAnchor constant:-12],
    [_recordButton.trailingAnchor constraintEqualToAnchor:locate.trailingAnchor],
    [_recordButton.bottomAnchor constraintEqualToAnchor:locate.topAnchor constant:-12],
    [_playButton.trailingAnchor constraintEqualToAnchor:locate.trailingAnchor],
    [_playButton.bottomAnchor constraintEqualToAnchor:_recordButton.topAnchor constant:-12],
  ]];
  [self updateToggles];
  [self offerWayBack];  // a way back loaded with the first region, before the card existed
  [self updateStats];
}

/// Menu with one checkable entry per road class group.
/// @return Menu reflecting the current class mask.
- (UIMenu*)roadsMenu {
  NSMutableArray<UIMenuElement*>* items = [NSMutableArray array];
  for (int i = 0; i < kClassGroupCount; ++i) {
    __weak VrstMapController* weak = self;
    UIAction* a = [UIAction actionWithTitle:@(std::string(kGroupNames[i]).c_str()) image:nil identifier:nil
                                    handler:^(__kindof UIAction*) { [weak toggleGroup:i]; }];
    a.state = (_opt.class_mask & kClassGroups[i]) ? UIMenuElementStateOn : UIMenuElementStateOff;
    [items addObject:a];
  }
  __weak VrstMapController* weak = self;
  UIAction* oneway = [UIAction actionWithTitle:@"Highlight oneway" image:nil identifier:nil
                                       handler:^(__kindof UIAction*) { [weak onOneway]; }];
  oneway.state = _opt.oneway ? UIMenuElementStateOn : UIMenuElementStateOff;
  UIAction* dots = [UIAction actionWithTitle:@"Show vertices" image:nil identifier:nil
                                     handler:^(__kindof UIAction*) { [weak onDots]; }];
  dots.state = _opt.show_vertices ? UIMenuElementStateOn : UIMenuElementStateOff;
  UIMenu* display = [UIMenu menuWithTitle:@"" image:nil identifier:nil options:UIMenuOptionsDisplayInline
                                 children:@[ oneway, dots ]];
  return [UIMenu menuWithTitle:@"Road classes" children:[items arrayByAddingObject:display]];
}

/// Shows or hides one road class group.
/// @param group Index into kClassGroups.
- (void)toggleGroup:(int)group {
  _opt.class_mask ^= kClassGroups[group];
  _roadsItem.menu = [self roadsMenu];
  [self redraw];
}

/// Tints the Names button (pink when on, grey when off) and refreshes the Roads menu
/// checkmarks (oneway, vertices).
- (void)updateToggles {
  _roadsItem.menu = [self roadsMenu];
  _namesItem.tintColor = _showLabels ? UIColor.systemPinkColor : UIColor.lightGrayColor;
}

/// Refreshes the stats line: counts, zoom and ground resolution, or the load error.
- (void)updateStats {
  if (_error) {
    _stats.text = [NSString stringWithFormat:@" %@ ", _error];
    return;
  }
  if (!_viewSet) return;
  const Vrst_float64 lat = inverse_mercator(_mapFrame.center()).lat * kPi / 180;
  NSString* gps = _hasFix ? [NSString stringWithFormat:@"GPS %.5f, %.5f  +-%.0f m", _fix.lat, _fix.lon, _fixAccuracy]
                          : @"GPS waiting";
  if (!_map) {
    _stats.text = [NSString stringWithFormat:@" No map yet: tap Maps to add a region \n %@ ", gps];
    return;
  }
  const std::vector<std::string> info = _map->describe();
  std::vector<std::string> status = status_lines(_mapStatus, *_map);
  if (_mapStatus.settled) status.resize(1);  // "loading done"; idle workers say nothing
  std::string work;
  for (const std::string& line : status) work += " " + line + " \n";
  NSString* rec = _recorder.recording()
                     ? [NSString stringWithFormat:@" REC %.0f s \n", _recorder.seconds([self now])]
                     : @"";
  NSString* road = _tracker && _roadLine ? [NSString stringWithFormat:@" \n %@", _roadLine] : @"";
  _stats.text = [NSString stringWithFormat:@"%@ %@ \n %s \n zoom %.2fx  %.2f m/pt \n%s %@%@ ",
                 rec, _region.name, info.empty() ? "" : info.front().c_str(), _view.scale / _initialScale,
                 [self pxPerPoint] * std::cos(lat) / _view.scale, work.c_str(), gps, road];
}

/// Toolbar: opens the console above the map (Split), fed from the start of the kept
/// log; closes it when it is open.
- (void)onConsole {
  if (_console.shown) {
    [_console close];
    return;
  }
  _log.record("ui", [self now]).text("event", "console_open");
  [_console clearLog];
  const Vrst_uint64 kept = _log.tail().size();
  _consoleSeen = _log.appended() - kept;
  [self feedConsoleAt:[self now]];
  [_console show:VrstConsoleLayoutSplit];
}

/// The console closed: logged, so a recording shows when the map got the screen back.
- (void)onConsoleClosed {
  _log.record("ui", [self now]).text("event", "console_closed");
}

/// Gives the console the provider status and the log lines written since the last call.
/// @param t Seconds since launch.
- (void)feedConsoleAt:(double)t {
  _consoleFedAt = t;
  NSMutableArray<NSString*>* status = [NSMutableArray array];
  if (_map) {
    for (const std::string& line : _map->describe()) [status addObject:@(line.c_str())];
    for (const std::string& line : status_lines(_map->status(), *_map)) [status addObject:@(line.c_str())];
  } else if (_error) {
    [status addObject:_error];
  }
  [_console setStatusLines:status];
  const std::deque<std::string>& tail = _log.tail();
  const Vrst_size fresh = static_cast<Vrst_size>(std::min<Vrst_uint64>(_log.appended() - _consoleSeen, tail.size()));
  _consoleSeen = _log.appended();
  NSMutableArray<NSString*>* lines = [NSMutableArray arrayWithCapacity:fresh];
  for (Vrst_size i = tail.size() - fresh; i < tail.size(); ++i) {
    NSString* line = @(readable_line(tail[i]).c_str());
    if (line) [lines addObject:line];  // nil for text that is not UTF-8
  }
  [_console appendLogLines:lines];
}

/// Toolbar: whole map.
- (void)onFit {
  [_debug showGesture:@"BUTTON Fit"];
  _log.record("ui", [self now]).text("event", "button_fit");
  [self fitView];
  [self redraw];
}

/// Toolbar: start view.
- (void)onStart {
  [_debug showGesture:@"BUTTON Start"];
  _log.record("ui", [self now]).text("event", "button_start");
  [self resetView];
  [self redraw];
}

/// Zoom button: 2x closer around the screen center, animated (zoomStepFor:).
- (void)onZoomIn {
  _pendingZoomLog += std::log(2.0);
  _log.record("ui", [self now]).text("event", "button_zoom_in");
  [self redraw];
}

/// Zoom button: 2x farther around the screen center, animated (zoomStepFor:).
- (void)onZoomOut {
  _pendingZoomLog -= std::log(2.0);
  _log.record("ui", [self now]).text("event", "button_zoom_out");
  [self redraw];
}

/// Applies part of the zoom asked for by the zoom buttons, so a tap glides instead of
/// jumping; several taps add up. Called on every display tick.
/// @param dt Seconds since the last tick.
- (void)zoomStepFor:(double)dt {
  if (_pendingZoomLog == 0 || !_viewSet) return;
  double step = _pendingZoomLog * (1 - std::exp(-std::max(dt, 0.0) / kZoomButtonSeconds));
  if (std::abs(_pendingZoomLog - step) < 1e-3) step = _pendingZoomLog;  // finish exactly
  _pendingZoomLog -= step;
  const CGSize size = self.view.bounds.size;
  [self zoomBy:std::exp(step) at:CGPointMake(size.width / 2, size.height / 2)];
  [self redraw];
}

/// Location button, like a phone map app: off -> Follow (the map keeps the position
/// in the center) -> Heading (also turns the map so the direction of travel points up)
/// -> Follow again (back to north up). While a track replays, its marker is the position.
- (void)onLocate {
  const Vrst_follow next = _follow == Vrst_follow::Follow ? Vrst_follow::Heading : Vrst_follow::Follow;
  [self setFollow:next];
  if (!_hasFix) [_debug showGesture:@"BUTTON Locate: GPS waiting"];
}

/// Changes the follow mode: icon, log, and the turn back to north up when Heading ends.
/// @param mode New mode.
- (void)setFollow:(Vrst_follow)mode {
  static constexpr const char* kNames[] = {"off", "follow", "heading"};
  static NSString* const kIcons[] = {@"location", @"location.fill", @"location.north.line.fill"};
  static NSString* const kShown[] = {@"FOLLOW off", @"FOLLOW on", @"FOLLOW heading up"};
  if (mode == _follow) return;
  if (_follow == Vrst_follow::Heading && mode == Vrst_follow::Follow) _angleTarget = 0;  // north up again
  if (mode != Vrst_follow::Follow) _angleTarget = NAN;
  _follow = mode;
  _anchorSet = NO;  // the next tick starts from what is at the dot's place now
  const auto i = static_cast<int>(mode);
  [_locateButton setImage:[UIImage systemImageNamed:kIcons[i]] forState:UIControlStateNormal];
  [_debug showGesture:kShown[i]];
  Vrst_log_record r = _log.record("ui", [self now]);
  r.text("event", "follow").text("mode", kNames[i]).flag("fix", _hasFix);
  if (_hasFix) r.num("lat", _fix.lat, 6).num("lon", _fix.lon, 6);
  [self redraw];
}

/// The position now: the last fix moved on along its course at its speed for the time
/// since it arrived (at most kMaxPredictSeconds), so the dot moves smoothly between 1 Hz
/// GPS updates. Standing still (below kMinCourseSpeed) it is the fix itself. A replayed
/// track sets the exact position on every tick: nothing to predict between fixes.
/// @param ahead Extra seconds to look ahead (the follow camera's lag).
/// @return Position.
- (Vrst_latlon)predictedFixAhead:(double)ahead {
  if (!_hasCourse || _speed < kMinCourseSpeed) return _fix;
  const double since = _trackPlaying ? 0.0 : std::clamp([self now] - _fixTime, 0.0, kMaxPredictSeconds);
  const double t = since + ahead;
  return moved(_fix, _course, _speed * t);
}

/// Where the followed position should be on screen: the center, or lower in Heading mode.
/// @return Fraction of the screen height (0 top, 1 bottom).
- (double)followDotY {
  return _follow == Vrst_follow::Heading ? kHeadingDotY : 0.5;
}

/// Moves the camera part of the way to the followed GPS position (and in Heading mode
/// to the course), so the 1 Hz GPS updates look like smooth motion. The target is where
/// the position will be kFollowSeconds later: the easing lags by that much, so while
/// moving steadily the dot stays exactly at its place instead of trailing behind it.
/// Called on every display tick; redraws only when the camera moved.
/// @param dt Seconds since the last tick.
- (void)followFor:(double)dt {
  if (_follow == Vrst_follow::Off || !_hasFix || !_viewSet || (_scenario && _scenario->running())) return;
  double angle = _view.angle;
  if (_follow == Vrst_follow::Heading && _hasCourse) angle = _course * kPi / 180;  // course clockwise = map turned counter-clockwise
  if (_follow == Vrst_follow::Follow && !std::isnan(_angleTarget)) angle = _angleTarget;
  const int w = [self fbWidth], h = [self fbHeight];
  const Vrst_vec2d fix = _mapFrame.to_world([self predictedFixAhead:kFollowSeconds]);
  const double dot_y = h * [self followDotY];
  if (!_anchorSet) {
    _followAnchor = screen_to_world(_view, w, h, w / 2.0, dot_y);
    _anchorSet = YES;
  }
  // The anchor eases toward the position and the rotation toward the course; the camera is
  // then placed so the anchor sits at the dot's place for the rotation of this frame, so a
  // turning map does not swing the dot away from it.
  const double k = 1 - std::exp(-std::max(dt, 0.0) / kFollowSeconds);
  const Vrst_vec2d da_w{(fix.x - _followAnchor.x) * k, (fix.y - _followAnchor.y) * k};
  const double da = std::remainder(angle - _view.angle, 2 * kPi) * k;  // the short way round
  _followAnchor = {_followAnchor.x + da_w.x, _followAnchor.y + da_w.y};
  const double new_angle = _view.angle + da;
  const Vrst_vec2d at = screen_to_world({_followAnchor, _view.scale, new_angle}, w, h, w / 2.0, dot_y);
  const Vrst_vec2d center{_followAnchor.x - (at.x - _followAnchor.x), _followAnchor.y - (at.y - _followAnchor.y)};
  const double px = std::hypot(center.x - _view.center.x, center.y - _view.center.y) * _view.scale;  // px moved
  if (px < 0.05 && std::abs(da) < 1e-4) {
    if (!std::isnan(_angleTarget)) _angleTarget = NAN;  // north reached
    return;
  }
  _view.center = center;
  _view.angle = new_angle;
  [self redraw];
}

/// Roads menu: oneway highlight.
- (void)onOneway {
  _opt.oneway = !_opt.oneway;
  [_debug showGesture:_opt.oneway ? @"BUTTON Oneway on" : @"BUTTON Oneway off"];
  [self updateToggles];
  [self redraw];
}

/// Roads menu: vertex dots.
- (void)onDots {
  _opt.show_vertices = !_opt.show_vertices;
  [_debug showGesture:_opt.show_vertices ? @"BUTTON Dots on" : @"BUTTON Dots off"];
  [self updateToggles];
  [self redraw];
}

/// Logs one touch change.
/// @param t The touch.
/// @param finger Finger number (1 = first finger down).
/// @param ended YES when the finger lifted or the touch was cancelled.
- (void)logTouch:(UITouch*)t finger:(NSUInteger)finger ended:(BOOL)ended {
  const CGPoint p = [t locationInView:self.view];
  _lastTouchAt = std::max(_lastTouchAt, t.timestamp);
  if (t.phase == UITouchPhaseBegan && _scenario && _scenario->running()) {
    _scenario->stop();  // the user takes over
    [self updateIdleTimer];
    _log.record("scenario", [self now]).text("event", "cancelled").text("name", _scenario->name());
    [_debug showGesture:@"TEST stopped by touch"];
  }
  static constexpr const char* kPhase[] = {"began", "moved", "stationary", "ended", "cancelled"};
  const auto phase = static_cast<std::size_t>(t.phase);
  _log.record("touch", [self now])
      .count("finger", finger)
      .text("phase", ended ? "ended" : (phase < std::size(kPhase) ? kPhase[phase] : "other"))
      .num("x", p.x, 1)
      .num("y", p.y, 1)
      .num("touch", t.timestamp - _t0, 4);
}

/// Display-link tick: logs main-thread stalls and writes the log about once a second.
/// @param now CACurrentMediaTime() of the tick.
/// @param gapMs Time since the previous tick in ms.
- (void)onTick:(CFTimeInterval)now gap:(double)gapMs {
  if (gapMs > kStallMs) _log.record("stall", now - _t0).num("gap_ms", gapMs, 1);
  if (_scenario && _scenario->running() && _viewSet) [self playScenarioAt:now - _t0];
  if (_trackPlaying && _viewSet) [self playTrackFor:gapMs / 1000];
  [self zoomStepFor:gapMs / 1000];
  [self followFor:gapMs / 1000];
  if (_map) [self logLoaderAt:now - _t0];
  if (_recorder.recording() && _viewSet) _recorder.sample(now - _t0, _view);
  [self updateRecordButtons];
  if (_recordStopAt > 0 && now - _t0 >= _recordStopAt) {
    _recordStopAt = 0;
    [self stopRecording];
  }
  if (_console.shown && now - _t0 - _consoleFedAt >= kConsoleSeconds) [self feedConsoleAt:now - _t0];
  _log.flush_if_due(now - _t0);
}

/// Logs the map provider's work: every event since the last tick ("build": worker
/// start / done / failed, and "settled" when everything on screen is loaded), and a
/// snapshot of the queue and the workers 4 times a second while pieces load, plus one
/// when loading is done ("queue"); idle snapshots would only repeat themselves.
/// @param t Seconds since launch.
- (void)logLoaderAt:(double)t {
  static constexpr const char* kKind[] = {"start", "done", "failed", "settled"};
  for (const Vrst_work_event& e : _map->take_events()) {
    Vrst_log_record r = _log.record("build", t - e.age_ms / 1000);
    r.text("event", kKind[static_cast<int>(e.kind)]);
    if (e.kind == Vrst_work_event_kind::Settled) continue;
    r.count("worker", static_cast<Vrst_uint64>(e.worker)).text("piece", _map->piece_name(e.key));
    if (e.kind != Vrst_work_event_kind::Started) r.num("ms", e.ms, 2);
    if (!e.detail.empty()) r.text("detail", e.detail);
  }
  if (t - _lastQueueLog < 0.25) return;
  const Vrst_provider_status s = _map->status();
  if (s.settled && _queueLoggedSettled) return;
  _lastQueueLog = t;
  _queueLoggedSettled = s.settled;
  Vrst_log_record r = _log.record("queue", t);
  r.count("threads", s.threads)
      .count("queued", s.queued)
      .count("building", s.working)
      .count("done", s.ready)
      .count("dropped", s.dropped_total)
      .count("built", s.done_total)
      .count("failed", s.failed_total)
      .count("missing", s.missing)
      .flag("settled", s.settled);
  for (Vrst_size w = 0; w < s.workers.size(); ++w) {
    const Vrst_worker_info& ws = s.workers[w];
    const std::string key = "w" + std::to_string(w);
    r.text(key, ws.busy ? _map->piece_name(ws.key) : "idle");
    if (ws.busy) r.num(key + "_ms", ws.busy_ms, 0).text(key + "_step", ws.step);
  }
  [self logStuckWorkers:s at:t];
}

/// Writes a "stuck" record for each worker that has been on one piece longer than
/// kStuckMs: the piece, its step, the slowest area so far and, when it is triangulating,
/// the exact input ring, so the build can be repeated on the Mac. Once per worker,
/// piece and area; at most kMaxStuckDumps per session.
/// @param s Provider status.
/// @param t Seconds since launch.
- (void)logStuckWorkers:(const Vrst_provider_status&)s at:(double)t {
  for (Vrst_size w = 0; w < s.workers.size(); ++w) {
    const Vrst_worker_info& ws = s.workers[w];
    if (!ws.busy || ws.busy_ms < _stuckMs || _stuckDumped.size() >= kMaxStuckDumps) continue;
    // The step text without its running time, so one area is dumped once.
    const std::string step = ws.step.substr(0, ws.step.find(" pts "));
    const std::string id = std::to_string(w) + " " + _map->piece_name(ws.key) + " " + step;
    if (!_stuckDumped.insert(id).second) continue;
    Vrst_log_record r = _log.record("stuck", t);
    r.count("worker", w).text("piece", _map->piece_name(ws.key)).num("busy_ms", ws.busy_ms, 0);
    for (const std::string& line : _map->work_dump(static_cast<int>(w))) {
      const Vrst_size colon = line.find(": ");
      if (colon != std::string::npos) r.text(line.substr(0, colon), line.substr(colon + 2));
    }
  }
}

/// Logs a gesture event.
/// @param kind Gesture name, e.g. "pinch".
/// @param g Its recognizer, for the state.
/// @param value Gesture value (zoom factor so far, speed, degrees) or NAN for none.
- (void)logGesture:(const char*)kind recognizer:(UIGestureRecognizer*)g value:(double)value {
  static constexpr const char* kState[] = {"possible", "began", "changed", "ended", "cancelled", "failed"};
  const auto state = static_cast<std::size_t>(g.state);
  Vrst_log_record r = _log.record("gesture", [self now]);
  r.text("kind", kind).text("state", state < std::size(kState) ? kState[state] : "other").count("touches",
                                                                                                    g.numberOfTouches);
  if (!std::isnan(value)) r.num("value", value, 3);
}

/// Tap on the stats box: debug menu (overlay, send logs, delete logs).
- (void)onStatsTap {
  _log.flush();
  const std::vector<std::filesystem::path> files = _log.files();
  NSString* sizes = [NSString stringWithFormat:@"%lu sessions, %.1f MB", (unsigned long)files.size(),
                                               static_cast<double>(_log.total_bytes()) / 1048576.0];
  UIAlertController* menu = [UIAlertController alertControllerWithTitle:@"Debug" message:sizes
                                                         preferredStyle:UIAlertControllerStyleActionSheet];
  __weak VrstMapController* weak = self;
  [menu addAction:[UIAlertAction actionWithTitle:_debug.hidden ? @"Show overlay" : @"Hide overlay"
                                           style:UIAlertActionStyleDefault
                                         handler:^(UIAlertAction*) { [weak toggleOverlay]; }]];
  [menu addAction:[UIAlertAction actionWithTitle:@"Send this session..." style:UIAlertActionStyleDefault
                                         handler:^(UIAlertAction*) { [weak shareLogs:NO]; }]];
  [menu addAction:[UIAlertAction actionWithTitle:[NSString stringWithFormat:@"Send all sessions (%lu)...",
                                                                            (unsigned long)files.size()]
                                           style:UIAlertActionStyleDefault
                                         handler:^(UIAlertAction*) { [weak shareLogs:YES]; }]];
  if (_scenario && _scenario->running()) {
    [menu addAction:[UIAlertAction actionWithTitle:@"Stop test" style:UIAlertActionStyleDefault
                                           handler:^(UIAlertAction*) { [weak stopScenario]; }]];
  } else {
    for (NSString* name in [self scenarioNames])
      [menu addAction:[UIAlertAction actionWithTitle:[([name hasPrefix:kRecordingPrefix] ? @"Play recording: " : @"Run test: ")
                                                         stringByAppendingString:name]
                                               style:UIAlertActionStyleDefault
                                             handler:^(UIAlertAction*) { [weak startScenario:name]; }]];
  }
  [menu addAction:[UIAlertAction actionWithTitle:@"Delete older sessions" style:UIAlertActionStyleDestructive
                                         handler:^(UIAlertAction*) { [weak deleteOldLogs]; }]];
  [menu addAction:[UIAlertAction actionWithTitle:@"Cancel" style:UIAlertActionStyleCancel handler:nil]];
  menu.popoverPresentationController.sourceView = _stats;
  [self presentViewController:menu animated:YES completion:nil];
}

// --- GPS track replay -------------------------------------------------------------

/// Directory of GPX tracks: Documents/tracks (visible in the Files app; devicectl copies
/// files there).
/// @return Path.
- (NSString*)trackDir {
  NSString* docs = NSSearchPathForDirectoriesInDomains(NSDocumentDirectory, NSUserDomainMask, YES).firstObject;
  return [docs stringByAppendingPathComponent:@"tracks"];
}

/// GPX files in the track directory, by name.
/// @return File names.
- (NSArray<NSString*>*)trackNames {
  NSMutableArray<NSString*>* names = [NSMutableArray array];
  for (NSString* f in [[NSFileManager.defaultManager contentsOfDirectoryAtPath:[self trackDir] error:nil]
           sortedArrayUsingSelector:@selector(compare:)])
    if ([f.pathExtension.lowercaseString isEqualToString:@"gpx"]) [names addObject:f];
  return names;
}

/// Loads a GPX track (a file in the track directory, or a full path), puts the camera on
/// its start and starts playing it, following the marker. A bad file is shown and logged.
/// @param name Track name.
- (void)loadTrack:(NSString*)name {
  NSString* path = name.absolutePath ? name : [[self trackDir] stringByAppendingPathComponent:name];
  try {
    Vrst_gpx_track t;
    t.load(path.UTF8String);
    if (t.empty()) throw std::runtime_error("no track points");
    _track = std::move(t);
  } catch (const std::exception& e) {
    _log.record("track", [self now]).text("event", "error").text("what", e.what());
    [_debug showGesture:@"TRACK error (see log)"];
    return;
  }
  _trackName = name.lastPathComponent;
  _trackDirty = YES;
  _trackTime = 0;
  _trackPlaying = YES;
  _trackBannerAt = 0;
  if (_follow == Vrst_follow::Off) [self setFollow:Vrst_follow::Follow];  // replay = driving: follow it
  _startCenter = _track.points().front();  // used by the first draw's start view
  _view.center = _mapFrame.to_world(_track.points().front());
  _log.record("track", [self now])
      .text("event", "play")
      .text("name", _trackName.UTF8String)
      .count("points", _track.points().size())
      .num("duration_s", _track.duration(), 1)
      .num("length_km", _track.length_m() / 1000, 2)
      .num("speed", _trackSpeed, 1);
  [_debug showGesture:[NSString stringWithFormat:@"TRACK %@  x%.0f", _trackName, _trackSpeed]];
  [self redraw];
}

/// Advances playback by real time. The replayed position is the GPS position while the
/// track plays (real fixes are ignored): fix, course and speed come from the track, and
/// the follow modes move the camera exactly as when driving.
/// @param seconds Real seconds since the previous display tick.
- (void)playTrackFor:(double)seconds {
  // A slow frame advances the track by at most 0.25 s of real time, so on screen it runs
  // at rate x _trackSpeed (rate < 1 only then).
  const double rate = seconds > 0 ? std::min(seconds, 0.25) / seconds : 1.0;
  _trackTime = std::min(_trackTime + std::min(seconds, 0.25) * _trackSpeed, _track.duration());
  const Vrst_track_sample ts = _track.sample(_trackTime);
  const double course = bearing_deg(ts.pos, _track.sample(std::min(_trackTime + 1, _track.duration())).pos);
  _fix = ts.pos;
  _fixTime = [self now];
  _fixAccuracy = 5;
  _hasFix = YES;
  _speed = ts.speed_kmh / 3.6 * _trackSpeed * rate;  // metres per second of screen time
  _travelKmh = ts.speed_kmh;
  if (!std::isnan(course) && ts.speed_kmh / 3.6 >= kMinCourseSpeed) {
    _course = course;
    _hasCourse = YES;
    _courseAt = [self now];
  }
  if (_routeWhenFix) [self routeToPin];  // the replayed position counts as the first fix
  [self checkRoute];
  const double t = [self now];
  if (t - _trackBannerAt > 1) {
    _trackBannerAt = t;
    const int at = static_cast<int>(_trackTime), total = static_cast<int>(_track.duration());
    [_debug updateGesture:[NSString stringWithFormat:@"TRACK %d:%02d / %d:%02d  x%.0f  %.0f km/h", at / 60, at % 60,
                                                     total / 60, total % 60, _trackSpeed, ts.speed_kmh]];
  }
  if (_trackTime >= _track.duration()) {
    _trackPlaying = NO;
    _speed = 0;
    _travelKmh = 0;
    _log.record("track", t).text("event", "finished").text("name", _trackName.UTF8String);
    [_debug showGesture:@"TRACK finished"];
  }
  [self redraw];
}

/// Uploads a newly loaded track, then draws the route, the driven part and the marker.
/// @param w Framebuffer width in px.
/// @param h Framebuffer height in px.
- (void)drawTrackWidth:(int)w height:(int)h {
  if (_track.empty()) return;
  if (_trackDirty) {
    std::vector<Vrst_vec2d> world;
    world.reserve(_track.points().size());
    for (const Vrst_latlon& c : _track.points()) world.push_back(_mapFrame.to_world(c));
    _renderer.set_track(world);
    _trackDirty = NO;
  }
  const Vrst_track_sample ts = _track.sample(_trackTime);
  _renderer.draw_track(_view, w, h, ts.index + 1, _mapFrame.to_world(ts.pos),
                       static_cast<Vrst_float32>(14 * [self pxPerPoint]));
}

/// Menu: pauses playback.
- (void)stopTrack {
  _trackPlaying = NO;
  _speed = 0;  // the dot stops where the track stopped
  _travelKmh = 0;
  _log.record("track", [self now]).text("event", "stopped").num("track_t", _trackTime, 1);
  [_debug showGesture:@"TRACK paused"];
}

/// Menu: continues playback (from the start when it had finished).
- (void)resumeTrack {
  if (_trackTime >= _track.duration()) _trackTime = 0;
  _trackPlaying = YES;
  _log.record("track", [self now]).text("event", "resumed").num("track_t", _trackTime, 1);
  [self redraw];
}

/// Menu: the camera follows the marker again.
- (void)followTrack {
  _log.record("track", [self now]).text("event", "follow_on");
  [self setFollow:Vrst_follow::Follow];
}

// --- test scenarios ----------------------------------------------------------------

/// Directory of user scenario files: Documents/scenarios (visible in the Files app).
/// @return Path.
- (NSString*)scenarioDir {
  NSString* docs = NSSearchPathForDirectoriesInDomains(NSDocumentDirectory, NSUserDomainMask, YES).firstObject;
  return [docs stringByAppendingPathComponent:@"scenarios"];
}

/// Writes the built-in scenario as `standard-example.txt` into the scenario directory,
/// once, so there is a file to copy and edit in the Files app.
- (void)writeExampleScenario {
  NSString* dir = [self scenarioDir];
  NSString* file = [dir stringByAppendingPathComponent:@"standard-example.txt"];
  NSFileManager* fm = NSFileManager.defaultManager;
  if ([fm fileExistsAtPath:file]) return;
  [fm createDirectoryAtPath:dir withIntermediateDirectories:YES attributes:nil error:nil];
  NSString* text = [[NSString alloc] initWithBytes:kStandardScenario.data()
                                            length:kStandardScenario.size()
                                          encoding:NSUTF8StringEncoding];
  [text writeToFile:file atomically:YES encoding:NSUTF8StringEncoding error:nil];
}

/// Directory of the scenarios shipped with the app (ios/scenarios in the repo).
/// @return Path inside the app bundle.
- (NSString*)bundledScenarioDir {
  return [NSBundle.mainBundle.resourcePath stringByAppendingPathComponent:@"scenarios"];
}

/// Scenarios the menu offers: "standard" (built in), the bundled ones by name, then every
/// .txt the user put in Documents/scenarios, by file name.
/// @return Names for startScenario:.
- (NSArray<NSString*>*)scenarioNames {
  NSMutableArray<NSString*>* names = [NSMutableArray arrayWithObject:@"standard"];
  NSFileManager* fm = NSFileManager.defaultManager;
  for (NSString* f in [[fm contentsOfDirectoryAtPath:[self bundledScenarioDir] error:nil]
           sortedArrayUsingSelector:@selector(compare:)])
    if ([f.pathExtension isEqualToString:@"txt"]) [names addObject:f.stringByDeletingPathExtension];
  for (NSString* f in [[fm contentsOfDirectoryAtPath:[self scenarioDir] error:nil]
           sortedArrayUsingSelector:@selector(compare:)])
    if ([f.pathExtension isEqualToString:@"txt"]) [names addObject:f];
  return names;
}

/// File of a scenario name: a bundled `<name>.txt`, a file in Documents/scenarios, or a
/// full path.
/// @param name Scenario name.
/// @return Path; the file may not exist.
- (NSString*)scenarioPath:(NSString*)name {
  if (name.absolutePath) return name;
  NSString* bundled = [[self bundledScenarioDir] stringByAppendingPathComponent:[name stringByAppendingPathExtension:@"txt"]];
  if ([NSFileManager.defaultManager fileExistsAtPath:bundled]) return bundled;
  return [[self scenarioDir] stringByAppendingPathComponent:name];
}

/// A round button on the map, added to the view; the caller places it.
/// @param symbol SF Symbol name.
/// @param color Icon color.
/// @param action Selector called on tap.
/// @return The button, kRoundButtonSize wide and high.
- (UIButton*)roundButton:(NSString*)symbol color:(UIColor*)color action:(SEL)action {
  UIButton* b = [UIButton buttonWithType:UIButtonTypeSystem];
  b.translatesAutoresizingMaskIntoConstraints = NO;
  [b setImage:[UIImage systemImageNamed:symbol] forState:UIControlStateNormal];
  b.tintColor = color;
  b.backgroundColor = [UIColor colorWithWhite:0.1 alpha:0.8];
  b.layer.cornerRadius = kRoundButtonSize / 2;
  [b addTarget:self action:action forControlEvents:UIControlEventTouchUpInside];
  [self.view addSubview:b];
  [NSLayoutConstraint activateConstraints:@[
    [b.widthAnchor constraintEqualToConstant:kRoundButtonSize],
    [b.heightAnchor constraintEqualToConstant:kRoundButtonSize],
  ]];
  return b;
}

/// Shows on the record and play buttons what a tap does now: record, or stop and save;
/// play, or stop playing. Cheap when nothing changed (called on every display tick).
- (void)updateRecordButtons {
  NSString* recIcon = _recorder.recording() ? @"stop.circle.fill" : @"record.circle";
  NSString* playIcon = _scenario && _scenario->running() ? @"stop.fill" : _trackPlaying ? @"pause.fill" : @"play.fill";
  if (![_recordButton.accessibilityIdentifier isEqualToString:recIcon]) {
    [_recordButton setImage:[UIImage systemImageNamed:recIcon] forState:UIControlStateNormal];
    _recordButton.accessibilityIdentifier = recIcon;
  }
  if (![_playButton.accessibilityIdentifier isEqualToString:playIcon]) {
    [_playButton setImage:[UIImage systemImageNamed:playIcon] forState:UIControlStateNormal];
    _playButton.accessibilityIdentifier = playIcon;
  }
}

/// Record button: starts recording, or stops and saves the recording.
- (void)onRecordButton {
  if (_recorder.recording()) {
    [self stopRecording];
  } else {
    [self startRecording];
  }
}

/// Play button: while a recording or test plays, stops it; while a GPS track is loaded,
/// its controls (trackMenu); otherwise what can be played (playMenu).
- (void)onPlayButton {
  if (_scenario && _scenario->running()) {
    [self stopScenario];
    return;
  }
  if (_track.empty()) {
    [self playMenu];
  } else {
    [self trackMenu];
  }
}

/// What can be played: the GPX tracks on the phone, a GPX file picked from Files, and
/// the saved recordings, newest first (each opens chooseRecording:).
- (void)playMenu {
  UIAlertController* menu = [UIAlertController alertControllerWithTitle:@"Play" message:nil
                                                         preferredStyle:UIAlertControllerStyleActionSheet];
  __weak VrstMapController* weak = self;
  for (NSString* name in [self trackNames])
    [menu addAction:[UIAlertAction actionWithTitle:[@"Track: " stringByAppendingString:name]
                                             style:UIAlertActionStyleDefault
                                           handler:^(UIAlertAction*) { [weak loadTrack:name]; }]];
  [menu addAction:[UIAlertAction actionWithTitle:@"Open GPX file..." style:UIAlertActionStyleDefault
                                         handler:^(UIAlertAction*) { [weak pickTrackFile]; }]];
  for (NSString* name in [self scenarioNames].reverseObjectEnumerator)
    if ([name hasPrefix:kRecordingPrefix])
      [menu addAction:[UIAlertAction actionWithTitle:[@"Recording: " stringByAppendingString:name]
                                               style:UIAlertActionStyleDefault
                                             handler:^(UIAlertAction*) { [weak chooseRecording:name]; }]];
  [menu addAction:[UIAlertAction actionWithTitle:@"Cancel" style:UIAlertActionStyleCancel handler:nil]];
  menu.popoverPresentationController.sourceView = _playButton;
  [self presentViewController:menu animated:YES completion:nil];
}

/// Controls of the loaded GPS track: pause or resume, replay speed, follow, another
/// track, close.
- (void)trackMenu {
  static constexpr double kSpeeds[] = {1, 5, 10, 30};
  const int at = static_cast<int>(_trackTime), total = static_cast<int>(_track.duration());
  NSString* where = [NSString stringWithFormat:@"%d:%02d / %d:%02d  x%.0f%@", at / 60, at % 60, total / 60, total % 60,
                                               _trackSpeed, _trackPlaying ? @"" : @"  paused"];
  UIAlertController* menu = [UIAlertController alertControllerWithTitle:_trackName message:where
                                                         preferredStyle:UIAlertControllerStyleActionSheet];
  __weak VrstMapController* weak = self;
  const auto add = [&](NSString* title, UIAlertActionStyle style, void (^action)(void)) {
    [menu addAction:[UIAlertAction actionWithTitle:title style:style handler:^(UIAlertAction*) { action(); }]];
  };
  if (_trackPlaying) {
    add(@"Pause", UIAlertActionStyleDefault, ^{ [weak stopTrack]; });
  } else {
    add(_trackTime >= _track.duration() ? @"Play again" : @"Resume", UIAlertActionStyleDefault, ^{ [weak resumeTrack]; });
  }
  for (const double s : kSpeeds)
    if (s != _trackSpeed)
      add([NSString stringWithFormat:@"Speed x%.0f", s], UIAlertActionStyleDefault, ^{ [weak setTrackSpeed:s]; });
  if (_follow == Vrst_follow::Off) add(@"Follow track", UIAlertActionStyleDefault, ^{ [weak followTrack]; });
  add(@"Other track...", UIAlertActionStyleDefault, ^{ [weak playMenu]; });
  add(@"Close track", UIAlertActionStyleDestructive, ^{ [weak closeTrack]; });
  [menu addAction:[UIAlertAction actionWithTitle:@"Cancel" style:UIAlertActionStyleCancel handler:nil]];
  menu.popoverPresentationController.sourceView = _playButton;
  [self presentViewController:menu animated:YES completion:nil];
}

/// Replay speed of the GPS track.
/// @param speed Track seconds per real second.
- (void)setTrackSpeed:(double)speed {
  _trackSpeed = speed;
  _log.record("track", [self now]).text("event", "speed").num("speed", speed, 0);
  [_debug showGesture:[NSString stringWithFormat:@"TRACK x%.0f", speed]];
}

/// Removes the GPS track from the map; the real GPS is the position again.
- (void)closeTrack {
  _log.record("track", [self now]).text("event", "closed").text("name", _trackName.UTF8String ?: "");
  _track = Vrst_gpx_track();
  _trackName = nil;
  _trackPlaying = NO;
  _speed = 0;
  _travelKmh = 0;
  _hasFix = NO;  // the replayed position is gone; the last real fix comes back below
  if (CLLocation* l = _location.location) [self locationManager:_location didUpdateLocations:@[ l ]];
  [_debug showGesture:@"TRACK closed"];
  [self redraw];
}

/// The iOS file picker for a GPX file (Files, iCloud Drive, Downloads, AirDrop).
- (void)pickTrackFile {
  NSMutableArray<UTType*>* types = [NSMutableArray arrayWithObject:UTTypeXML];
  if (UTType* gpx = [UTType typeWithFilenameExtension:@"gpx"]) [types insertObject:gpx atIndex:0];
  UIDocumentPickerViewController* picker = [[UIDocumentPickerViewController alloc] initForOpeningContentTypes:types
                                                                                                      asCopy:YES];
  picker.delegate = self;
  [self presentViewController:picker animated:YES completion:nil];
}

/// A GPX file was picked: copied into the track folder (replacing one of the same name)
/// and played.
/// @param controller The picker.
/// @param urls The picked file (a copy the picker made).
- (void)documentPicker:(UIDocumentPickerViewController*)controller didPickDocumentsAtURLs:(NSArray<NSURL*>*)urls {
  NSURL* url = urls.firstObject;
  if (!url) return;
  NSFileManager* fm = NSFileManager.defaultManager;
  NSString* name = url.lastPathComponent;
  if (![name.pathExtension.lowercaseString isEqualToString:@"gpx"]) name = [name stringByAppendingPathExtension:@"gpx"];
  NSString* dest = [[self trackDir] stringByAppendingPathComponent:name];
  NSError* error = nil;
  [fm createDirectoryAtPath:[self trackDir] withIntermediateDirectories:YES attributes:nil error:nil];
  [fm removeItemAtPath:dest error:nil];
  const BOOL ok = [fm copyItemAtURL:url toURL:[NSURL fileURLWithPath:dest] error:&error];
  Vrst_log_record r = _log.record("track", [self now]);
  r.text("event", "imported").text("name", name.UTF8String ?: "").flag("ok", ok);
  if (!ok) {
    r.text("error", error.localizedDescription.UTF8String ?: "");
    [_debug showGesture:@"TRACK not copied (see log)"];
    return;
  }
  if (!_track.empty()) [self closeTrack];
  [self loadTrack:name];
}

/// What to do with one recording: play it or share the file.
/// @param name Recording file name in Documents/scenarios.
- (void)chooseRecording:(NSString*)name {
  UIAlertController* menu = [UIAlertController alertControllerWithTitle:name message:nil
                                                         preferredStyle:UIAlertControllerStyleActionSheet];
  __weak VrstMapController* weak = self;
  [menu addAction:[UIAlertAction actionWithTitle:@"Play" style:UIAlertActionStyleDefault
                                         handler:^(UIAlertAction*) { [weak startScenario:name]; }]];
  [menu addAction:[UIAlertAction actionWithTitle:@"Share..." style:UIAlertActionStyleDefault
                                         handler:^(UIAlertAction*) { [weak shareRecording:name]; }]];
  [menu addAction:[UIAlertAction actionWithTitle:@"Cancel" style:UIAlertActionStyleCancel handler:nil]];
  menu.popoverPresentationController.sourceView = _playButton;
  [self presentViewController:menu animated:YES completion:nil];
}

/// Opens the share sheet (AirDrop, Mail, Messages, Files ...) with a recording file.
/// @param name Recording file name in Documents/scenarios.
- (void)shareRecording:(NSString*)name {
  _log.record("ui", [self now]).text("event", "share_recording").text("file", name.UTF8String);
  NSURL* url = [NSURL fileURLWithPath:[[self scenarioDir] stringByAppendingPathComponent:name]];
  UIActivityViewController* share = [[UIActivityViewController alloc] initWithActivityItems:@[ url ]
                                                                      applicationActivities:nil];
  share.popoverPresentationController.sourceView = _playButton;
  [self presentViewController:share animated:YES completion:nil];
}

/// Starts recording the camera path (whatever moves the map); a playing test or
/// recording is stopped first, so only the user's own moves are recorded.
- (void)startRecording {
  if (!_viewSet || _recorder.recording()) return;
  if (_scenario && _scenario->running()) [self stopScenario];
  _recorder.start([self now], _view, _mapFrame.center(), [self pxPerPoint]);
  _log.record("ui", [self now]).text("event", "record_start");
  [_debug showGesture:@"REC started"];
  [self redraw];
}

/// Ends the recording and saves it as `rec-<YYYYMMDD-HHMMSS>.txt` in Documents/scenarios,
/// where the play button offers it. Does nothing when not recording.
- (void)stopRecording {
  if (!_recorder.recording()) return;
  const double seconds = _recorder.seconds([self now]);
  const std::string text = _recorder.finish([self now]);
  NSDateFormatter* fmt = [[NSDateFormatter alloc] init];
  fmt.dateFormat = @"yyyyMMdd-HHmmss";
  NSString* name = [NSString stringWithFormat:@"%@%@.txt", kRecordingPrefix, [fmt stringFromDate:NSDate.date]];
  NSString* dir = [self scenarioDir];
  [NSFileManager.defaultManager createDirectoryAtPath:dir withIntermediateDirectories:YES attributes:nil error:nil];
  NSString* body = [[NSString alloc] initWithBytes:text.data() length:text.size() encoding:NSUTF8StringEncoding];
  const BOOL saved = [body writeToFile:[dir stringByAppendingPathComponent:name] atomically:YES
                              encoding:NSUTF8StringEncoding error:nil];
  _log.record("ui", [self now])
      .text("event", "record_stop")
      .text("file", name.UTF8String)
      .num("seconds", seconds, 1)
      .flag("saved", saved);
  [_debug showGesture:saved ? [NSString stringWithFormat:@"SAVED %@ (%.0f s)", name, seconds] : @"REC not saved"];
  [self redraw];
}

/// Starts a scenario: "standard", a file in the scenario directory, or a full path.
/// A bad file is reported on screen and in the log, and nothing starts.
/// @param name Scenario name.
- (void)startScenario:(NSString*)name {
  try {
    if ([name isEqualToString:@"standard"]) {
      _scenario = Vrst_scenario::parse("standard", kStandardScenario);
    } else {
      NSString* path = [self scenarioPath:name];
      NSString* text = [NSString stringWithContentsOfFile:path encoding:NSUTF8StringEncoding error:nil];
      if (!text) throw std::runtime_error(std::string("cannot read scenario ") + path.UTF8String);
      _scenario = Vrst_scenario::parse(name.UTF8String, text.UTF8String);
    }
  } catch (const std::exception& e) {
    _log.record("scenario", [self now]).text("event", "error").text("what", e.what());
    [_debug showGesture:@"TEST error (see log)"];
    return;
  }
  _scenario->start([self now]);
  _loggedSteps = 0;
  [self updateIdleTimer];
  _log.record("scenario", [self now])
      .text("event", "start")
      .text("name", _scenario->name())
      .count("steps", _scenario->steps().size())
      .num("max_s", _scenario->max_seconds(), 1);
  [self logScenarioStep];
  [self redraw];
}

/// Stops the playing scenario (menu).
- (void)stopScenario {
  if (!_scenario || !_scenario->running()) return;
  _scenario->stop();
  [self updateIdleTimer];
  _log.record("scenario", [self now]).text("event", "stopped").text("name", _scenario->name());
  [_debug showGesture:@"TEST stopped"];
}

/// Logs every step begun since the last call (up to the one playing now) and shows the
/// current one.
- (void)logScenarioStep {
  const Vrst_size now_index = std::min(_scenario->step_index(), _scenario->steps().size() - 1);
  for (; _loggedSteps <= now_index && _loggedSteps < _scenario->steps().size(); ++_loggedSteps)
    _log.record("scenario", [self now])
        .text("event", "step")
        .count("step", _loggedSteps)
        .text("text", _scenario->steps()[_loggedSteps].text);
  if (_scenario->step_index() >= _scenario->steps().size()) return;
  [_debug showGesture:[NSString stringWithFormat:@"TEST %lu/%lu  %s", (unsigned long)now_index + 1,
                                                 (unsigned long)_scenario->steps().size(),
                                                 _scenario->steps()[now_index].text.c_str()]];
}

/// Plays the scenario up to a time and redraws when the camera moved.
/// @param t Seconds since launch.
- (void)playScenarioAt:(double)t {
  Vrst_scenario_frame f;
  f.fb_w = [self fbWidth];
  f.fb_h = [self fbHeight];
  f.px_per_point = [self pxPerPoint];
  f.min_scale = _initialScale * 0.1;  // same limits as the gestures (zoomBy:at:)
  f.max_scale = 2000.0;
  f.tiles_ready = _mapStatus.settled;
  f.world_origin = _mapFrame.center();  // view steps are in degrees
  const Vrst_scenario_tick tick = _scenario->advance(t, _view, f);
  if (tick.jump)
    _view = _mapFrame.start_view(tick.jump->at, tick.jump->mpp, f.px_per_point, f.fb_w, f.fb_h);
  if (tick.step_changed) [self logScenarioStep];
  if (tick.finished) {
    _loggedSteps = _scenario->steps().size();
    [self updateIdleTimer];
    _log.record("scenario", t).text("event", "finished").text("name", _scenario->name());
    [_debug showGesture:@"TEST finished"];
  }
  if (tick.moved) {
    _lastMoveAt = CACurrentMediaTime();
    [self redraw];
  }
}

/// Hides or shows the debug overlay; logging goes on either way.
- (void)toggleOverlay {
  _debug.hidden = !_debug.hidden;
  _log.record("ui", [self now]).text("event", _debug.hidden ? "overlay_hidden" : "overlay_shown");
}

/// Eye button: hides both info boxes (stats box and debug overlay) for a clean map, or
/// shows them again. Logging goes on either way; the eye shows what a tap will do.
- (void)onBoxes {
  const BOOL hide = !_stats.hidden;
  _stats.hidden = hide;
  _debug.hidden = hide;
  [_boxesButton setImage:[UIImage systemImageNamed:hide ? @"eye.slash" : @"eye"] forState:UIControlStateNormal];
  _log.record("ui", [self now]).text("event", hide ? "boxes_hidden" : "boxes_shown");
}

/// Opens the share sheet (AirDrop, Mail, Files ...) with session log files.
/// @param all YES for every stored session, NO for the current one only.
- (void)shareLogs:(BOOL)all {
  _log.record("ui", [self now]).text("event", all ? "share_all" : "share_current");
  _log.flush();
  NSMutableArray<NSURL*>* urls = [NSMutableArray array];
  const std::vector<std::filesystem::path> files = all ? _log.files() : std::vector{_log.path()};
  for (const std::filesystem::path& f : files)
    [urls addObject:[NSURL fileURLWithPath:@(f.string().c_str())]];
  if (urls.count == 0) return;
  UIActivityViewController* share = [[UIActivityViewController alloc] initWithActivityItems:urls
                                                                      applicationActivities:nil];
  share.popoverPresentationController.sourceView = _stats;
  [self presentViewController:share animated:YES completion:nil];
}

/// Deletes every session file except the current one.
- (void)deleteOldLogs {
  _log.delete_old();
  _log.record("ui", [self now]).text("event", "deleted_old_logs");
}

/// Toolbar: place names.
- (void)onNames {
  _showLabels = !_showLabels;
  [_debug showGesture:_showLabels ? @"BUTTON Names on" : @"BUTTON Names off"];
  [self updateToggles];
  [self redraw];
}

// --- GPS position ------------------------------------------------------------------

/// Asks for location permission (when in use) and starts position updates.
- (void)startLocation {
  _location = [[CLLocationManager alloc] init];
  _location.delegate = self;
  _location.desiredAccuracy = kCLLocationAccuracyBest;
  _location.distanceFilter = 2;  // metres; a car moves more than this per update
  [_location requestWhenInUseAuthorization];
}

/// Starts updates once the user allowed location access.
/// @param manager Location manager.
- (void)locationManagerDidChangeAuthorization:(CLLocationManager*)manager {
  const CLAuthorizationStatus s = manager.authorizationStatus;
  if (s == kCLAuthorizationStatusAuthorizedWhenInUse || s == kCLAuthorizationStatusAuthorizedAlways)
    [manager startUpdatingLocation];
}

/// Stores the newest position and redraws the marker.
/// @param manager Location manager.
/// @param locations New positions, oldest first.
- (void)locationManager:(CLLocationManager*)manager didUpdateLocations:(NSArray<CLLocation*>*)locations {
  (void)manager;
  CLLocation* l = locations.lastObject;
  if (!l || l.horizontalAccuracy < 0) return;  // negative accuracy = invalid fix
  if (_trackPlaying) return;  // the replayed track is the position meanwhile
  _fix = {l.coordinate.latitude, l.coordinate.longitude};
  _fixTime = [self now];
  _fixAccuracy = l.horizontalAccuracy;
  _speed = std::max(l.speed, 0.0);  // -1 when unknown
  _travelKmh = _speed * 3.6;
  _hasFix = YES;
  if (l.course >= 0 && l.speed >= kMinCourseSpeed) {  // course is -1 when unknown
    _course = l.course;
    _hasCourse = YES;
    _courseAt = [self now];
  }
  if (!_autoFollowed && _follow == Vrst_follow::Off) {
    _autoFollowed = YES;  // the first fix: the map centers on the user once by itself
    [self setFollow:Vrst_follow::Follow];
  }
  if (_routeWhenFix) [self routeToPin];  // the route was waiting for this
  [self checkRoute];
  [self redraw];
}

/// Location errors (no permission, no signal) keep the last marker; the stats line
/// says "GPS waiting" until a first fix arrives.
/// @param manager Location manager.
/// @param error Error.
- (void)locationManager:(CLLocationManager*)manager didFailWithError:(NSError*)error {
  (void)manager;
  (void)error;
}

// --- gestures ------------------------------------------------------------------

/// Pan, pinch, rotate, double tap and two-finger tap on the map view.
- (void)addGestures {
  UIPanGestureRecognizer* pan = [[UIPanGestureRecognizer alloc] initWithTarget:self action:@selector(onPan:)];
  pan.maximumNumberOfTouches = 1;
  UIPinchGestureRecognizer* pinch = [[UIPinchGestureRecognizer alloc] initWithTarget:self action:@selector(onPinch:)];
  UIRotationGestureRecognizer* rot = [[UIRotationGestureRecognizer alloc] initWithTarget:self
                                                                                  action:@selector(onRotate:)];
  pinch.delegate = self;
  rot.delegate = self;
  UITapGestureRecognizer* dbl = [[UITapGestureRecognizer alloc] initWithTarget:self action:@selector(onDoubleTap:)];
  dbl.numberOfTapsRequired = 2;
  UITapGestureRecognizer* two = [[UITapGestureRecognizer alloc] initWithTarget:self action:@selector(onTwoFingerTap:)];
  two.numberOfTouchesRequired = 2;
  // Lifting two fingers after a quick pinch must not also count as a two-finger tap:
  // that zoomed out 2x and undid the pinch (session log 2026-11-07: all 107 taps fired at
  // the same moment a pinch ended). The tap waits until pinch and twist have failed.
  [two requireGestureRecognizerToFail:pinch];
  [two requireGestureRecognizerToFail:rot];
  _pinchRecognizer = pinch;
  _rotateRecognizer = rot;
  UILongPressGestureRecognizer* hold = [[UILongPressGestureRecognizer alloc] initWithTarget:self action:@selector(onHold:)];
  hold.minimumPressDuration = kHoldSeconds;
  for (UIGestureRecognizer* g in @[ pan, pinch, rot, dbl, two, hold ]) [self.view addGestureRecognizer:g];
  [_debug trackTouchesOf:self.view];
}

/// Lets pinch and rotation run together, like in Apple Maps; no other pair, so a tap
/// cannot fire on top of a pinch.
/// @param a First recognizer.
/// @param b Second recognizer.
/// @return YES only for pinch + rotation.
- (BOOL)gestureRecognizer:(UIGestureRecognizer*)a
    shouldRecognizeSimultaneouslyWithGestureRecognizer:(UIGestureRecognizer*)b {
  return (a == _pinchRecognizer && b == _rotateRecognizer) || (a == _rotateRecognizer && b == _pinchRecognizer);
}

/// Zoom limits: 0.1x the fit scale out, 2000 px per metre in.
/// @param factor Zoom factor to apply.
/// @param p Fixed point in view points.
- (void)zoomBy:(Vrst_float64)factor at:(CGPoint)p {
  const CGFloat s = [self pxPerPoint];
  zoom_at(_view, [self fbWidth], [self fbHeight], p.x * s, p.y * s, factor, _initialScale * 0.1, 2000.0);
}

/// One-finger drag: the map follows the finger.
/// @param g Pan recognizer.
- (void)onPan:(UIPanGestureRecognizer*)g {
  if (!_viewSet) return;
  const CGPoint t = [g translationInView:self.view];
  const CGFloat s = [self pxPerPoint];
  pan_by(_view, t.x * s, t.y * s);
  [g setTranslation:CGPointZero inView:self.view];
  const CGPoint vel = [g velocityInView:self.view];
  [self logGesture:"pan" recognizer:g value:std::hypot(vel.x, vel.y)];
  if (g.state == UIGestureRecognizerStateBegan) [_debug showGesture:@"PAN"];
  if (g.state == UIGestureRecognizerStateBegan) [self setFollow:Vrst_follow::Off];  // the user looks elsewhere
  if (g.state == UIGestureRecognizerStateEnded)
    [_debug showGesture:[NSString stringWithFormat:@"PAN end %.0f pt/s", std::hypot(vel.x, vel.y)]];
  [self redraw];
}

/// Pinch: zooms around the fingers' centroid and pans when the centroid moves.
/// @param g Pinch recognizer.
- (void)onPinch:(UIPinchGestureRecognizer*)g {
  if (!_viewSet) return;
  const CGPoint c = [g locationInView:self.view];
  if (g.state == UIGestureRecognizerStateBegan) _pinchStartScale = _view.scale;
  if (g.state == UIGestureRecognizerStateBegan || g.numberOfTouches != _lastTouches) {
    _lastCentroid = c;  // a lifted or added finger moves the centroid; do not jump
    _lastTouches = g.numberOfTouches;
  }
  const CGFloat s = [self pxPerPoint];
  pan_by(_view, (c.x - _lastCentroid.x) * s, (c.y - _lastCentroid.y) * s);
  _lastCentroid = c;
  [self zoomBy:g.scale at:c];
  g.scale = 1;
  [self logGesture:"pinch" recognizer:g value:_view.scale / _pinchStartScale];
  NSString* zoom = [NSString stringWithFormat:@"PINCH x%.2f", _view.scale / _pinchStartScale];
  if (g.state == UIGestureRecognizerStateEnded || g.state == UIGestureRecognizerStateCancelled)
    [_debug showGesture:zoom];
  else
    [_debug updateGesture:zoom];
  [self redraw];
}

/// Two-finger twist: rotates the map around the fingers' centroid.
/// @param g Rotation recognizer; UIKit rotation is clockwise on screen.
- (void)onRotate:(UIRotationGestureRecognizer*)g {
  if (!_viewSet) return;
  const CGPoint c = [g locationInView:self.view];
  const CGFloat s = [self pxPerPoint];
  rotate_at(_view, [self fbWidth], [self fbHeight], c.x * s, c.y * s, -g.rotation);
  if (g.state == UIGestureRecognizerStateBegan) _rotationSum = 0;
  if (g.state == UIGestureRecognizerStateBegan && _follow == Vrst_follow::Heading) {
    [self setFollow:Vrst_follow::Follow];
    _angleTarget = NAN;  // the user turns the map: keep their rotation, not north up
  }
  _rotationSum += g.rotation;
  g.rotation = 0;
  [self logGesture:"rotate" recognizer:g value:_rotationSum * 180 / kPi];
  // Pinch and twist run together; name the twist only once it is clearly one.
  if (g.state == UIGestureRecognizerStateEnded && std::abs(_rotationSum) > 0.05)
    [_debug showGesture:[NSString stringWithFormat:@"ROTATE %+.0f deg", _rotationSum * 180 / kPi]];
  [self redraw];
}

/// Double tap: zoom in 2x at the tap.
/// @param g Tap recognizer.
- (void)onDoubleTap:(UITapGestureRecognizer*)g {
  if (!_viewSet) return;
  [self logGesture:"double_tap" recognizer:g value:NAN];
  [_debug showGesture:@"DOUBLE TAP -> zoom in 2x"];
  [self zoomBy:2.0 at:[g locationInView:self.view]];
  [self redraw];
}

/// Two-finger tap: zoom out 2x around the fingers.
/// @param g Tap recognizer.
- (void)onTwoFingerTap:(UITapGestureRecognizer*)g {
  if (!_viewSet) return;
  [self logGesture:"two_finger_tap" recognizer:g value:NAN];
  [_debug showGesture:@"2-FINGER TAP -> zoom out 2x"];
  [self zoomBy:0.5 at:[g locationInView:self.view]];
  [self redraw];
}

@end

/// Application delegate: one window; VrstRootController holds the map and the console.
@interface VrstAppDelegate : UIResponder <UIApplicationDelegate>
/// The app's only window.
@property(strong, nonatomic) UIWindow* window;
/// The map, for links opened in the app.
@property(strong, nonatomic) VrstMapController* map;
@end

@implementation VrstAppDelegate

/// Creates the window with the map.
/// @param application The app.
/// @param options Launch options; unused.
/// @return YES.
- (BOOL)application:(UIApplication*)application didFinishLaunchingWithOptions:(NSDictionary*)options {
  (void)application;
  (void)options;
  self.window = [[UIWindow alloc] initWithFrame:UIScreen.mainScreen.bounds];
  VrstDebugConsole* console = [[VrstDebugConsole alloc] initWithFrame:CGRectZero];
  VrstMapController* map = [[VrstMapController alloc] init];
  map.console = console;
  self.map = map;
  self.window.rootViewController = [[VrstRootController alloc] initWithMap:map console:console];
  [self.window makeKeyAndVisible];
  return YES;
}

/// verst://share?text=...&items=... from the share extension: the map shows it.
/// @param application The app.
/// @param url The link.
/// @param options Unused.
/// @return YES when it was a share link.
- (BOOL)application:(UIApplication*)application openURL:(NSURL*)url options:(NSDictionary*)options {
  (void)application;
  (void)options;
  if (![url.scheme isEqualToString:@"verst"] || ![url.host isEqualToString:@"share"]) return NO;
  NSString* text = @"";
  NSString* items = @"";
  for (NSURLQueryItem* q in [NSURLComponents componentsWithURL:url resolvingAgainstBaseURL:NO].queryItems) {
    if ([q.name isEqualToString:@"text"]) text = q.value ?: @"";
    if ([q.name isEqualToString:@"items"]) items = q.value ?: @"";
  }
  [self.map showShared:text items:items];
  return YES;
}

@end

/// iOS entry point.
/// @param argc Argument count.
/// @param argv Launch arguments; `--center` and `--mpp` are read by the controller.
/// @return Never returns in practice.
int main(int argc, char* argv[]) {
  @autoreleasepool {
    return UIApplicationMain(argc, argv, nil, NSStringFromClass(VrstAppDelegate.class));
  }
}
