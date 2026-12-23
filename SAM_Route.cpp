// Author: Stavan Mehta, Affaan Fakih
// Version: Pilot Initial (V0)

#include <bits/stdc++.h>
#include "Header_Files/Router.hpp"
#include "Header_Files/Layout_Files.hpp"
#include "Header_Files/Cleanup.hpp"
#include "Header_Files/Options.hpp"
#include "Header_Files/Power.hpp"
#include "Header_Files/Repair.hpp"
using namespace std;

unordered_map<unsigned int, vector<CornerStitch*>> polysByNet, metalsByNet, lisByNet, substrateByNet;

int main(int argc, char** argv) {
    initDebug();
    mainMetalAttr = getenv("SAM_MET1_FIRST") ? L_M1 : L_LI;     // see Layers.hpp
    Options opt;
    if (!parseOptions(argc, argv, opt)) { printUsage(cerr); return 1; }
    if (opt.help) { printUsage(cout); return 0; }
    if (filesystem::is_directory(opt.input)) return routeFolder(argv[0], opt, opt.input);
    if (!initTech(opt.tech, opt.confDir)) return 1;     // read layout.conf (+ prs2net.conf) before anything uses a rule
    if (mainMetalAttr == L_LI) { diffPadW = diffLiPadW; diffPadH = diffLiPadH; }   // li pad from the licon rule, else 5 x 5
    else { viaTable[VIA_LI_M1].lowW = viaTable[VIA_LI_M1].lowH = 0; viaTable[VIA_POLY_LI].topW = viaTable[VIA_POLY_LI].topH = 0; }                   // met1 first: the old full-size li pad
    string inputFile = resolveInput(opt.input, techRules.rectInitDir);
    string outputFile = resolveOutput(opt.output, inputFile);
    filesystem::create_directories("SAM_Files");        // debug tile dumps go here
    if (!getenv("SAM_ONE_TRY") && !getenv("SAM_EARLY_PINS") && !getenv("SAM_NO_POWER") && !getenv("SAM_NO_RETRY") && mainMetalAttr == L_LI)
        return routeWithSecondChance(argv[0], opt, inputFile, outputFile);   // a long pin bridge: also try the pins before the routing, keep the better (Options.hpp)

    // Create plane roots
    CornerStitch* planeRoots[3];
    CornerStitch* bloatedRoots[3];
    for (int i = 0; i < 3; i++) {
        planeRoots[i] = new CornerStitch(-30, -30);
        bloatedRoots[i] = new CornerStitch(-30, -30);
    }

    viaPlaneRoots = planeRoots;   // lets electricallyAdjacent follow via footprints between planes

    loadRectsFromFile(inputFile, planeRoots, bloatedRoots, rectsByLayer);
    {   // the cell outline (Boundary.hpp): the bbox line of the input, or the box round the shapes
        long mnx = LONG_MAX, mny = LONG_MAX, mxx = LONG_MIN, mxy = LONG_MIN;
        for (auto& kv : rectsByLayer) for (auto& r : kv.second) {
            mnx = min(mnx, r.lx); mny = min(mny, r.ly); mxx = max(mxx, r.lx + (long)r.wx); mxy = max(mxy, r.ly + (long)r.wy);
        }
        setCellBoundary(mnx, mny, mxx, mxy);
    }

    DBG(D_PLANES) << "\n=== PLANE " << 0 << " ===\n";
    exportTiles(planeRoots[0], "SAM_Files/plane0.sam");
    DBG(D_PLANES) << "\n=== PLANE " << 1 << " ===\n";
    exportTiles(planeRoots[1], "SAM_Files/plane1.sam");
    DBG(D_PLANES) << "\n=== PLANE " << 2 << " ===\n";
    exportTiles(planeRoots[2], "SAM_Files/plane2.sam");

    // Choose which layers to route this run. Default = polysilicon
    vector<int> routingAttrs;
    if (!opt.layers.empty()) {
        stringstream ss(opt.layers);
        string token;
        while (getline(ss, token, ',')) {
            unsigned int a = fileLayerToAttr(token);       // names as in layout.conf: polysilicon, m2 (= met1)
            if (a == L_POLY) routingAttrs.push_back(a);
            else if (a == L_M1 || a == L_LI) {}                  // the main metal is always routed; naming it is allowed
            else if (a == L_NONE) cerr << "Unknown layer name in arg: " << token << "\n";
            else cerr << "Layer " << token << " is not a routing layer, ignoring\n";
        }
    } else {
        routingAttrs.push_back(L_POLY);
    }
    routingAttrs.push_back(mainMetalAttr);
    int MAX_ITERS = 8;

    substrateByNet.clear();
    rebuildLayerByNet(L_NDIFF, planeRoots, substrateByNet, rectsByLayer);
    rebuildLayerByNet(L_PDIFF, planeRoots, substrateByNet, rectsByLayer);

    for (auto& kv : substrateByNet) {
    unsigned int net = kv.first;
    if (net == getNetId("#")) continue;

    // Find the tile with a same-net top neighbor (the bottom tile of the L)
    // and use the shared X overlap between them to place the contact on the top tile
    for (CornerStitch* tile : kv.second) {

        CornerStitch* topTile = nullptr;
        for (auto* n : rightNeighbors(tile))
            if (n && !n->isSpace()  && n->getAttr() == tile->getAttr()) { topTile = n; break; }

        if (!topTile) {
            // Lone tile, place normally
            int side = (tile->getAttr() == L_PDIFF) ? 0 : 1;
            placeContactSquare(planeRoots[layerNameToPlane("ndiff")],
                               planeRoots[mainMetalPlane()],
                               mainMetalAttr, side, tile, net);
            continue;
        }
        // Shared X range between tile and its top neighbor
        long shared_lx = min(tile->getllx(), topTile->getllx());
        long shared_rx = max(tile->geturx(), topTile->geturx());

        const long SQW = diffPadW, SQH = diffPadH;   // pad size on the main metal (Layers.hpp)
        if (shared_rx - shared_lx < SQW) continue; // too narrow

        long x_margin  = (shared_rx - shared_lx - SQW) / 2;
        long square_lx = shared_lx + x_margin;

        // Place on topTile's Y, centered vertically within it
        long y_margin;
        long square_ly;
        if((topTile->getury() - topTile->getlly()) / 2 < (tile->getury() - tile->getlly()) / 2){
            y_margin = (topTile->getury() - topTile->getlly() - SQH) / 2;
            square_ly = topTile->getlly() + y_margin;

        }
        else{
            y_margin  = (tile->getury() - tile->getlly() - SQH) / 2;
            square_ly = tile->getlly() + y_margin;
        }
        

        bool placedPad = false;
        for (auto& [px, py] : diffusionPadOrigins(planeRoots[layerNameToPlane("ndiff")], {tile, topTile}, square_lx, square_ly))
            if (insertTileRect(planeRoots[mainMetalPlane()], px, py, SQW, SQH, mainMetalAttr, net)) {
                recordDiffusionContact(px, py, SQW, SQH, net, tile->getAttr());
                placedPad = true;
                break;
            }
        if (!placedPad && insertTileRect(planeRoots[mainMetalPlane()], square_lx, square_ly, SQW, SQH, mainMetalAttr, net))
            recordDiffusionContact(square_lx, square_ly, SQW, SQH, net, tile->getAttr());   // too small for a legal cut: keep the connection
        coalesce(planeRoots[mainMetalPlane()], 10);
    }
}

    bool interlayerViasDone = false;
    if (mainMetalAttr == L_LI) {
        // li first: plan the poly contacts now, while the gate stubs are still free, so the routers work around them.
        rebuildRectsByLayer(planeRoots, rectsByLayer);
        placeInterlayerVias(planeRoots, bloatedRoots, rectsByLayer);
        interlayerViasDone = true;
    }
    long longestPin = 0;                                          // the most poly any pin added (STATS: maxpin)
    if (getenv("SAM_EARLY_PINS") && mainMetalAttr == L_LI) {      // pins before the routing: the wires then route round them
        rebuildRectsByLayer(planeRoots, rectsByLayer);
        addSignalPins(planeRoots, bloatedRoots, rectsByLayer);
        for (const PinResult& r : pinResults) {
            longestPin = max(longestPin, r.cost);
            if (r.state) DBG(D_SUMMARY) << "pin (planned): " << r.net << (r.state == 1 ? " contact added\n" : " NO METAL\n");
        }
    }
    for (int layer : routingAttrs) {
        int iter = 0;
        // the start of the main metal layer is remembered for the order pass (see improveByOrder)
        static const int ORDER_TRIALS = getenv("SAM_ORDER") ? atoi(getenv("SAM_ORDER")) : 0;
        const bool orderPassHere = ORDER_TRIALS > 0 && layer == mainMetalAttr && interlayerViasDone;
        Snapshot layerStart; vector<DiffusionContact> contactsAtStart;
        if (orderPassHere) { rebuildRectsByLayer(planeRoots, rectsByLayer); layerStart = takeSnapshot(planeRoots, rectsByLayer); contactsAtStart = diffusionContacts; }
        bool qualityChecked = false;   // the detour pass runs once per layer
        while (true) {
            DBG(D_SUMMARY) << "Layer " << layer << " Iteration: " << iter + 1 << "\n"; 
            
            if (iter++ > MAX_ITERS) {
                DBG(D_SUMMARY) << "Max Iterations Reached for layer " << layer << "\n";
                static const int RIPUP_ROUNDS = getenv("SAM_RIPUP") ? atoi(getenv("SAM_RIPUP")) : 12;   // total rip-up attempts per run; 0 = off
                if (RIPUP_ROUNDS > 0 && ripUpAndReroute(layer, planeRoots, bloatedRoots, rectsByLayer, MAX_ITERS, RIPUP_ROUNDS)) {
                    iter = 0;
                    continue;
                }
                // last resort: also take a neighbour's poly via out (see ripUpViasAndReroute)
                if (RIPUP_ROUNDS > 0 && ripUpViasAndReroute(layer, planeRoots, bloatedRoots, rectsByLayer, MAX_ITERS)) {
                    iter = 0;
                    continue;
                }
                for (auto& kv : (layer == L_POLY ? polysByNet : metalsByNet))   // nets this layer gave up on
                    if (kv.first != getNetId("#") && kv.second.size() > 1) runStats.unrouted++;
                break;
            }
            if(iter == 2) {
                // exportTiles(planeRoots[0], "SAM_Files/plane0_routed.sam");
                // exportTiles(planeRoots[1], "SAM_Files/plane1_routed.sam");
                // exportTiles(planeRoots[2], "SAM_Files/plane2_routed.sam");
                // exportRect(planeRoots, "Routed.rect");
                //assert(false);
            }
            // Route ONLY this layer
            routeLayer(layer, planeRoots, bloatedRoots, rectsByLayer, iter);

            polysByNet.clear();
            metalsByNet.clear();
            lisByNet.clear();

            rebuildLayerByNet(L_POLY, planeRoots, polysByNet, rectsByLayer);
            rebuildLayerByNet(L_LI, planeRoots, lisByNet, rectsByLayer);
            rebuildLayerByNet(mainMetalAttr, planeRoots, metalsByNet, rectsByLayer);

            // Remove fully routed nets
            if (fullyRoutedNetsByAttr.count(L_POLY)) {
                for (auto netId : fullyRoutedNetsByAttr[L_POLY])
                    polysByNet.erase(netId);
            }
            if (fullyRoutedNetsByAttr.count(L_LI)) {
                for (auto netId : fullyRoutedNetsByAttr[L_LI])
                    lisByNet.erase(netId);
            }
            if (fullyRoutedNetsByAttr.count(mainMetalAttr)) {
                for (auto netId : fullyRoutedNetsByAttr[mainMetalAttr])
                    metalsByNet.erase(netId);
            }

            auto allDone = [](const unordered_map<unsigned int, vector<CornerStitch*>> &m) {
                for (const auto &kv : m) {
                    if (kv.first == getNetId("#")) continue;
                    if (kv.second.size() > 1) return false;
                }
                return true;
            };

            bool done = false;
            if (layer == L_POLY) done = allDone(polysByNet);
            else if (layer == mainMetalAttr) done = allDone(metalsByNet);
                        if(layer == mainMetalAttr && done && !interlayerViasDone){
                DBG(D_VIA) << "\n=== Placing inter-layer vias (poly -> LI -> M1) ===\n";
                
                placeInterlayerVias(planeRoots, bloatedRoots, rectsByLayer);
                // exportTiles(planeRoots[0], "SAM_Files/plane0_routed.sam");
                // exportTiles(planeRoots[1], "SAM_Files/plane1_routed.sam");
                // exportTiles(planeRoots[2], "SAM_Files/plane2_routed.sam");
                // assert(false);

                fullyRoutedNetsByAttr[mainMetalAttr].clear();  // force re-check of the main metal nets
                iter = 0;
                interlayerViasDone = true;
                polysByNet.clear();
                metalsByNet.clear();
                lisByNet.clear();

                rebuildLayerByNet(L_POLY, planeRoots, polysByNet, rectsByLayer);
                rebuildLayerByNet(L_LI, planeRoots, lisByNet, rectsByLayer);
                rebuildLayerByNet(mainMetalAttr, planeRoots, metalsByNet, rectsByLayer);

                continue;
            }
            if (done && !qualityChecked) {   // the layer is connected: now look at routes that took a long detour
                qualityChecked = true;
                if (orderPassHere && improveByOrder(layer, layerStart, contactsAtStart, planeRoots, bloatedRoots, rectsByLayer, MAX_ITERS, ORDER_TRIALS) > 0) {
                    rebuildRectsByLayer(planeRoots, rectsByLayer);
                    polysByNet.clear(); metalsByNet.clear(); lisByNet.clear();
                    rebuildLayerByNet(L_POLY, planeRoots, polysByNet, rectsByLayer);
                    rebuildLayerByNet(L_LI, planeRoots, lisByNet, rectsByLayer);
                    rebuildLayerByNet(mainMetalAttr, planeRoots, metalsByNet, rectsByLayer);
                }
                static const int QUALITY_TRIALS = getenv("SAM_QUALITY") ? atoi(getenv("SAM_QUALITY")) : 12;   // trial re-routes per layer; 0 = off
                if (QUALITY_TRIALS > 0 && improveDetours(layer, planeRoots, bloatedRoots, rectsByLayer, MAX_ITERS, QUALITY_TRIALS) > 0) {
                    rebuildRectsByLayer(planeRoots, rectsByLayer);
                    polysByNet.clear(); metalsByNet.clear(); lisByNet.clear();
                    rebuildLayerByNet(L_POLY, planeRoots, polysByNet, rectsByLayer);
                    rebuildLayerByNet(L_LI, planeRoots, lisByNet, rectsByLayer);
                    rebuildLayerByNet(mainMetalAttr, planeRoots, metalsByNet, rectsByLayer);
                }
            }
            if (done) {
                DBG(D_SUMMARY) << "Layer " << attrToLayerName(layer) << " fully routed\n";
                break;
            }
        }
        if (orderPassHere) dropSnapshot(layerStart);     // the remembered start of the layer is no longer needed
    }
   
    // CornerStitch* t =  findTileContaining(planeRoots[0], 25,12);
    // placeViaOnMetal(planeRoots,t,bloatedRoots,rectsByLayer);
    // changeAttrRect(planeRoots[0],-20,-20,10,10,L_POLYCON);
    // after routing: every supply gets an mcon and an 8 x 8 met1 pad, then every port (inrect / outrect net) gets a metal pin (Power.hpp)
    int supplyPads = addSupplyPads(planeRoots, rectsByLayer);
    for (const PowerResult& r : powerResults)
        DBG(D_SUMMARY) << "power: " << r.net << (r.placed ? " pad at (" + to_string(r.padX) + "," + to_string(r.padY) + ")" : string(" NO PAD (" + r.why + ")")) << "\n";
    int newPins = addSignalPins(planeRoots, bloatedRoots, rectsByLayer);
    repairMissing(planeRoots, bloatedRoots, rectsByLayer, MAX_ITERS, supplyPads, newPins);
    for (const PinResult& r : pinResults) longestPin = max(longestPin, r.cost);
    long missingNow = 0;
    for (const PowerResult& r : powerResults) if (!r.placed) ++missingNow;
    for (const PinResult& r : pinResults) if (r.state == 2) ++missingNow;   // still no room for a pad or pin: clear the wires, place it first, route again (Repair.hpp)
    for (const PinResult& r : pinResults)
        if (r.state) DBG(D_SUMMARY) << "pin: " << r.net << " (" << r.kind << ") " << (r.state == 1 ? "was poly only: contact added" : "NO METAL, contact could not be placed") << "\n";

    finalizeVias(planeRoots);   // cut all contact squares now that routing is finished
    finishGeometry(planeRoots, !getenv("SAM_NO_CLEANUP"));   // fill notches, then merge tiles (Cleanup.hpp)
    // one-line quality summary (category: summary)
    long vPL = 0, vLM = 0, vPLM = 0;
    for (const auto& v : viaRecords) { if (v.stack == VIA_POLY_LI) vPL++; else if (v.stack == VIA_LI_M1) vLM++; else vPLM++; }
 // wandering: how much longer the routes are than the distance between their ports
    long detourTotal = 0;
    for (const RouteRec& r : routeLog) if (r.alive) {
        if (getenv("SAM_LIST_ROUTES")) cerr << "route: " << netList[r.net] << " plane " << r.plane << " len " << r.len << " ideal " << r.ideal << " (" << r.srcX << "," << r.srcY << ")-(" << r.dstX << "," << r.dstY << ")\n";
        detourTotal += max(0L, r.len - r.ideal);
        if (r.len - r.ideal >= 25) DBG(D_SUMMARY) << "wander: net " << netList[r.net] << " (id " << r.net << ") plane " << r.plane << " length " << r.len << " ports " << r.ideal << " apart (" << r.srcX << "," << r.srcY << ")-(" << r.dstX << "," << r.dstY << ")\n";
    }
    DBG(D_SUMMARY) << "STATS cell=" << filesystem::path(inputFile).stem().string()
        << " len(poly/li/m1)=" << runStats.length[0] << "/" << runStats.length[1] << "/" << runStats.length[2]
        << " bends=" << runStats.bends[0] + runStats.bends[1] + runStats.bends[2]
        << " vias(poly-li/li-m1/stack)=" << vPL << "/" << vLM << "/" << vPLM
        << " deadFronts=" << runStats.deadFronts << " ripups=" << runStats.ripups << " unrouted=" << runStats.unrouted << " detour=" << detourTotal << " pads=" << supplyPads << "/" << powerResults.size() << " pins=" << newPins << "/" << pinResults.size() << " missing=" << missingNow << " maxpin=" << longestPin << "\n";
    
    exportTiles(planeRoots[0], "SAM_Files/plane0_routed.sam");
    exportTiles(planeRoots[1], "SAM_Files/plane1_routed.sam");
    exportTiles(planeRoots[2], "SAM_Files/plane2_routed.sam");
    exportRect(planeRoots, outputFile);
    if (exportShiftX || exportShiftY) DBG(D_SUMMARY) << "shift: " << filesystem::path(inputFile).stem().string() << " moved by (" << exportShiftX << "," << exportShiftY << ")\n";
    cerr << "Routed " << inputFile << " -> " << outputFile << "\n";
    if (opt.picture) writePicture(argv[0], outputFile);

    return 0;
}