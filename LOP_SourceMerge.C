#define __TBB_show_deprecation_message_atomic_H
#define __TBB_show_deprecation_message_task_H

#include <LOP/LOP_Node.h>
#include <LOP/LOP_Error.h>
#include <GU/GU_Detail.h>
#include <GEO/GEO_ConvertParms.h>
#include <GEO/GEO_PrimPoly.h>
#include <GEO/GEO_Primitive.h>
#include <GA/GA_ElementGroup.h>
#include <HUSD/HUSD_DataHandle.h>
#include <HUSD/HUSD_EditLayers.h>
#include <HUSD/HUSD_FindPrims.h>
#include <HUSD/HUSD_ObjectImport-2.0.h>
#include <HUSD/HUSD_PathSet.h>
#include <HUSD/HUSD_TimeCode.h>
#include <HUSD/XUSD_Data.h>
#include <HUSD/XUSD_Utils.h>
#include <OBJ/OBJ_Node.h>
#include <OP/OP_Operator.h>
#include <OP/OP_OperatorTable.h>
#include <CH/CH_ExprLanguage.h>
#include <PRM/PRM_Callback.h>
#include <PRM/PRM_ChoiceList.h>
#include <PRM/PRM_Include.h>
#include <PRM/PRM_SpareData.h>
#include <SOP/SOP_Node.h>
#include <sys/SYS_Version.h>
#include <UT/UT_DSOVersion.h>
#include <UT/UT_Matrix4.h>
#include <UT/UT_String.h>
#include <UT/UT_StringMap.h>
#include <UT/UT_WorkBuffer.h>

#include <pxr/base/arch/pragmas.h>
ARCH_PRAGMA_PUSH
ARCH_PRAGMA_MACRO_TOO_FEW_ARGUMENTS
#include <pxr/usd/usd/stage.h>
#include <pxr/usd/usdGeom/basisCurves.h>
#include <pxr/usd/usdGeom/mesh.h>
#include <pxr/usd/usdGeom/points.h>
#include <pxr/usd/usdGeom/xform.h>
#include <pxr/usd/usdUtils/flattenLayerStack.h>
#include <pxr/usd/sdf/attributeSpec.h>
#include <pxr/usd/sdf/copyUtils.h>
#include <pxr/usd/sdf/layer.h>
#include <pxr/usd/sdf/primSpec.h>
#include <pxr/usd/sdf/propertySpec.h>
#include <pxr/usd/sdf/relationshipSpec.h>
#include <pxr/usd/sdf/variantSetSpec.h>
#include <pxr/usd/sdf/variantSpec.h>
ARCH_PRAGMA_POP

#include <algorithm>
#include <map>
#include <set>
#include <sstream>
#include <string>
#include <unordered_map>
#include <vector>

PXR_NAMESPACE_USING_DIRECTIVE

namespace
{

static bool
isSplineCurvePrimitive(const GA_Primitive *prim)
{
    int type = prim->getTypeId().get();
    return type == GEO_PRIMNURBCURVE || type == GEO_PRIMBEZCURVE
        || type == GEO_PRIMCIRCLE;
}

static void
authorObjectTransform(const UsdGeomXformable &xformable,
    const UT_DMatrix4 *object_transform, const UsdTimeCode &time_code)
{
    if (!object_transform)
        return;

    // Houdini uses row vectors; USD uses column vectors.
    double matrix_values[4][4];
    for (int row = 0; row < 4; ++row)
        for (int col = 0; col < 4; ++col)
            matrix_values[row][col] = (*object_transform)(col, row);
    UsdGeomXformOp matrix_op = xformable.MakeMatrixXform();
    const GfMatrix4d matrix(matrix_values);
    matrix_op.Set(matrix);
    matrix_op.Set(matrix, time_code);
}

static bool
importGeometryToStage(const UsdStageRefPtr &stage,
    const GU_DetailHandle &geo, const char *prim_path, double time,
    const UT_DMatrix4 *object_transform)
{
    const GU_Detail *gdp = geo.gdp();
    if (!stage || !gdp || !prim_path || !prim_path[0])
        return false;

    GU_Detail converted(gdp);
    GA_PrimitiveGroup convert_group(converted);
    for (GA_Iterator it(converted.getPrimitiveRange()); !it.atEnd(); ++it)
    {
        const GA_Primitive *prim = converted.getPrimitive(it.getOffset());
        if (prim && !isSplineCurvePrimitive(prim)
            && !prim->isFamily(GEO_FAMILY_FACE)
            && !prim->isFamily(GEO_FAMILY_CURVE))
            convert_group.add(prim);
    }
    if (convert_group.entries())
    {
        GEO_ConvertParms parms;
        parms.setSourceDetail(&converted);
        parms.setDestDetail(&converted);
        parms.primGroup = &convert_group;
        converted.convert(parms);
    }

    VtArray<GfVec3f> points;
    std::unordered_map<GA_Offset, int> point_indices;
    for (GA_Iterator it(converted.getPointRange()); !it.atEnd(); ++it)
    {
        GA_Offset offset = it.getOffset();
        const UT_Vector3 &pos = converted.getPos3(offset);
        point_indices[offset] = points.size();
        points.push_back(GfVec3f(pos.x(), pos.y(), pos.z()));
    }
    if (points.empty())
        return false;

    if (!SdfPath::IsValidPathString(prim_path))
        return false;
    const SdfPath root_path(prim_path);
    if (root_path.IsEmpty())
        return false;
    const UsdTimeCode time_code(time);
    const bool transform_on_geometry =
        object_transform && root_path.IsAbsoluteRootPath();
    if (!root_path.IsAbsoluteRootPath())
    {
        UsdGeomXform root = UsdGeomXform::Define(stage, root_path);
        if (!root)
            return false;
        authorObjectTransform(root, object_transform, time_code);
    }

    VtArray<int> face_counts;
    VtArray<int> face_indices;
    VtArray<int> curve_counts;
    VtArray<GfVec3f> curve_points;
    VtArray<float> curve_widths;
    for (GA_Iterator it(converted.getPrimitiveRange()); !it.atEnd(); ++it)
    {
        const GEO_Primitive *prim =
            static_cast<const GEO_Primitive *>(converted.getPrimitive(it.getOffset()));
        if (!prim)
            continue;

        GA_Size vertex_count = prim->getVertexCount();
        if (isSplineCurvePrimitive(prim))
        {
            int segments = prim->getTypeId() == GEO_PRIMCIRCLE
                ? 64 : SYSmax(16, static_cast<int>(vertex_count) * 4);
            curve_counts.push_back(segments + 1);
            for (int i = 0; i <= segments; ++i)
            {
                UT_Vector4 pos;
                if (prim->evaluatePoint(pos, float(i) / segments) != 0)
                    return false;
                curve_points.push_back(GfVec3f(pos.x(), pos.y(), pos.z()));
                curve_widths.push_back(0.01f);
            }
        }
        else
        {
            bool open_polygon = prim->getTypeId() == GEO_PRIMPOLY
                && !static_cast<const GEO_PrimPoly *>(prim)->isClosed();
            if ((prim->isFamily(GEO_FAMILY_CURVE) || open_polygon)
                && vertex_count >= 2)
            {
                curve_counts.push_back(static_cast<int>(vertex_count));
                for (GA_Size i = 0; i < vertex_count; ++i)
                {
                    auto found = point_indices.find(prim->getPointOffset(i));
                    if (found == point_indices.end())
                        return false;
                    curve_points.push_back(points[found->second]);
                    curve_widths.push_back(0.01f);
                }
            }
            else if (prim->isFamily(GEO_FAMILY_FACE) && vertex_count >= 3)
            {
                face_counts.push_back(static_cast<int>(vertex_count));
                for (GA_Size i = 0; i < vertex_count; ++i)
                {
                    auto found = point_indices.find(prim->getPointOffset(i));
                    if (found == point_indices.end())
                        return false;
                    face_indices.push_back(found->second);
                }
            }
        }
    }

    if (!face_counts.empty())
    {
        UsdGeomMesh mesh = UsdGeomMesh::Define(
            stage, root_path.AppendChild(TfToken("mesh")));
        if (!mesh)
            return false;
        mesh.CreatePointsAttr().Set(points, time_code);
        mesh.CreateFaceVertexCountsAttr().Set(face_counts, time_code);
        mesh.CreateFaceVertexIndicesAttr().Set(face_indices, time_code);
        mesh.CreateOrientationAttr().Set(TfToken("rightHanded"), time_code);
        if (transform_on_geometry)
            authorObjectTransform(mesh, object_transform, time_code);
    }

    if (!curve_counts.empty())
    {
        UsdGeomBasisCurves curve = UsdGeomBasisCurves::Define(
            stage, root_path.AppendChild(TfToken("curves")));
        if (!curve)
            return false;
        curve.CreatePointsAttr().Set(curve_points, time_code);
        curve.CreateCurveVertexCountsAttr().Set(curve_counts, time_code);
        curve.CreateTypeAttr().Set(TfToken("linear"), time_code);
        curve.CreateWrapAttr().Set(TfToken("nonperiodic"), time_code);
        curve.CreateWidthsAttr().Set(curve_widths, time_code);
        if (transform_on_geometry)
            authorObjectTransform(curve, object_transform, time_code);
    }

    if (face_counts.empty() && curve_counts.empty())
    {
        UsdGeomPoints points_prim = UsdGeomPoints::Define(
            stage, root_path.AppendChild(TfToken("points")));
        if (!points_prim)
            return false;
        points_prim.CreatePointsAttr().Set(points, time_code);
        VtArray<float> widths(points.size(), 0.01f);
        points_prim.CreateWidthsAttr().Set(widths, time_code);
        if (transform_on_geometry)
            authorObjectTransform(points_prim, object_transform, time_code);
    }
    return true;
}

static bool
isChildField(const TfToken &field)
{
    return field == SdfChildrenKeys->PrimChildren
        || field == SdfChildrenKeys->PropertyChildren
        || field == SdfChildrenKeys->VariantChildren
        || field == SdfChildrenKeys->VariantSetChildren;
}

static void
copySpecFields(const SdfSpecHandle &source, const SdfSpecHandle &target)
{
    for (const TfToken &field : source->ListFields())
    {
        if (!isChildField(field))
            target->SetField(field, source->GetField(field));
    }
}

static void
mergeChildOrder(const SdfSpecHandle &source, const SdfSpecHandle &target,
    const TfToken &field)
{
    std::vector<TfToken> merged;
    if (source->HasField(field))
    {
        const VtValue value = source->GetField(field);
        if (value.IsHolding<std::vector<TfToken>>())
            merged = value.UncheckedGet<std::vector<TfToken>>();
    }
    if (target->HasField(field))
    {
        const VtValue value = target->GetField(field);
        if (value.IsHolding<std::vector<TfToken>>())
        {
            for (const TfToken &name : value.UncheckedGet<std::vector<TfToken>>())
            {
                if (std::find(merged.begin(), merged.end(), name) == merged.end())
                    merged.push_back(name);
            }
        }
    }
    if (!merged.empty())
        target->SetField(field, VtValue(merged));
}

static bool
mergePrimSpec(const SdfLayerRefPtr &source_layer,
    const SdfLayerRefPtr &target_layer, const SdfPath &path)
{
    const SdfPrimSpecHandle source = source_layer->GetPrimAtPath(path);
    if (!source)
        return false;
    const SdfPrimSpecHandle target = SdfCreatePrimInLayer(target_layer, path);
    if (!target)
        return false;

    copySpecFields(source, target);
    for (const SdfPrimSpecHandle &child : source->GetNameChildren())
    {
        if (!mergePrimSpec(source_layer, target_layer, child->GetPath()))
            return false;
    }
    for (const SdfPropertySpecHandle &property : source->GetProperties())
    {
        if (!SdfCopySpec(source_layer, property->GetPath(),
            target_layer, property->GetPath()))
            return false;
    }
    for (const auto &entry : source->GetVariantSets())
    {
        const SdfVariantSetSpecHandle &variant_set = entry.second;
        if (!SdfCopySpec(source_layer, variant_set->GetPath(),
            target_layer, variant_set->GetPath()))
            return false;
    }

    mergeChildOrder(source, target, SdfChildrenKeys->PrimChildren);
    mergeChildOrder(source, target, SdfChildrenKeys->PropertyChildren);
    mergeChildOrder(source, target, SdfChildrenKeys->VariantSetChildren);
    return true;
}

static bool
mergeLayerContent(const SdfLayerRefPtr &target, const SdfLayerRefPtr &source)
{
    if (!target || !source)
        return false;

    const SdfSpecHandle source_root =
        source->GetObjectAtPath(SdfPath::AbsoluteRootPath());
    const SdfSpecHandle target_root =
        target->GetObjectAtPath(SdfPath::AbsoluteRootPath());
    if (!source_root || !target_root)
        return false;

    copySpecFields(source_root, target_root);
    for (const SdfPrimSpecHandle &prim : source->GetRootPrims())
    {
        if (!mergePrimSpec(source, target, prim->GetPath()))
            return false;
    }
    mergeChildOrder(source_root, target_root, SdfChildrenKeys->PrimChildren);
    return true;
}

class SOPImportStyle
{
public:
    SOPImportStyle(HUSD_AutoWriteLock &writelock, int mode)
        : myWriteLock(writelock), myMode(mode)
    {
    }

    bool initialize()
    {
        if (myMode == 0)
            return true;

        const UsdStageRefPtr &stage = myWriteLock.data()->stage();
        if (!stage)
            return false;

        if (myMode == 2)
            myTarget = SdfLayer::CreateAnonymous("ObjectMergeSublayer");
        else
            myTarget = stage->GetEditTarget().GetLayer();

        return myTarget != nullptr;
    }

    bool finishImport()
    {
        if (myMode == 0 || !myTarget)
            return true;

        const UsdStageRefPtr &stage = myWriteLock.data()->stage();
        if (!stage)
            return false;

        if (myMode == 1)
        {
            myTarget->SetPermissionToEdit(true);
            stage->SetEditTarget(myTarget);
        }
        else
        {
            std::vector<std::string> sublayers =
                stage->GetRootLayer()->GetSubLayerPaths();
            const std::string target_identifier = myTarget->GetIdentifier();
            sublayers.erase(std::remove_if(sublayers.begin(), sublayers.end(),
                [&target_identifier](const std::string &path)
                {
                    return path == target_identifier;
                }), sublayers.end());
            stage->GetRootLayer()->SetSubLayerPaths(sublayers);
            stage->SetEditTarget(stage->GetRootLayer());
        }

        SdfLayerRefPtrVector explicit_layers;
        const SdfLayerRefPtr sop_layer = HUSDflattenLayerPartitions(
            stage, HUSD_FLATTEN_SOP_LAYERS, explicit_layers);
        if (!sop_layer || !mergeLayerContent(myTarget, sop_layer))
            return false;

        std::vector<std::string> sublayers =
            stage->GetRootLayer()->GetSubLayerPaths();
        sublayers.erase(std::remove_if(sublayers.begin(), sublayers.end(),
            [](const std::string &path)
            {
                return path.find(".sop") != std::string::npos &&
                    path.find(":SDF_FORMAT_ARGS:") != std::string::npos;
            }), sublayers.end());
        stage->GetRootLayer()->SetSubLayerPaths(sublayers);
        if (myMode == 2)
            HUSDcopyMinimalRootPrimMetadata(myTarget, stage->GetRootLayer());
        const std::string target_identifier = myTarget->GetIdentifier();
        if (std::find(sublayers.begin(), sublayers.end(), target_identifier) ==
            sublayers.end())
            sublayers.insert(sublayers.begin(), target_identifier);
        stage->GetRootLayer()->SetSubLayerPaths(sublayers);
        stage->SetEditTarget(myTarget);
        return true;
    }

private:
    HUSD_AutoWriteLock &myWriteLock;
    int myMode;
    SdfLayerRefPtr myTarget;
};

static bool
importSOPWithNativeLayer(HUSD_AutoWriteLock &writelock,
    SOP_Node *sop, OP_Context &context, const SdfPath &prim_path,
    const UT_DMatrix4 *object_transform, double time)
{
    if (!sop || prim_path.IsEmpty())
        return false;

    const UsdStageRefPtr &stage = writelock.data()->stage();
    if (!stage)
        return false;

    std::set<std::string> existing_root_children;
    if (prim_path.IsAbsoluteRootPath())
    {
        for (const UsdPrim &child : stage->GetPseudoRoot().GetChildren())
            existing_root_children.insert(child.GetName().GetString());
    }

    UT_StringMap<UT_StringHolder> import_args;
    import_args["pathprefix"] = UT_StringHolder(prim_path.GetText());
    import_args["pathattr"] = UT_StringHolder("path,name");
    import_args["prefixabsolutepaths"] = UT_StringHolder("1");
    import_args["packedprims"] = UT_StringHolder("nativeinstances");
    import_args["setmissingwidths"] = UT_StringHolder("0.01");

    HUSD_ObjectImport2 importer(writelock);
    importer.recordSOPForImport(sop, context, import_args,
        prim_path.GetText(), prim_path.GetText());
    importer.importAllRecordedSOPs(false);

    if (!prim_path.IsAbsoluteRootPath())
    {
        if (object_transform && !object_transform->isIdentity())
        {
            UsdGeomXform root = UsdGeomXform::Define(stage, prim_path);
            if (!root)
                return false;
            authorObjectTransform(root, object_transform, UsdTimeCode(time));
        }
        return true;
    }

    bool imported_anything = false;
    for (const UsdPrim &child : stage->GetPseudoRoot().GetChildren())
    {
        if (existing_root_children.count(child.GetName().GetString()))
            continue;
        imported_anything = true;
        UsdGeomXformable xformable(child);
        if (xformable && object_transform && !object_transform->isIdentity())
            authorObjectTransform(xformable, object_transform, UsdTimeCode(time));
    }
    return imported_anything;
}

static void
pruneUnmatchedChildren(const SdfPrimSpecHandle &parent,
    const SdfPathVector &selected_paths)
{
    SdfPrimSpecHandleVector children(
        parent->GetNameChildren().begin(), parent->GetNameChildren().end());
    for (const SdfPrimSpecHandle &child : children)
    {
        const SdfPath path = child->GetPath();
        bool selected = false;
        bool selected_descendant = false;
        for (const SdfPath &selected_path : selected_paths)
        {
            if (path == selected_path)
            {
                selected = true;
                break;
            }
            if (selected_path.HasPrefix(path))
                selected_descendant = true;
        }

        if (selected)
            continue;
        if (selected_descendant)
            pruneUnmatchedChildren(child, selected_paths);
        else
            parent->RemoveNameChild(child);
    }
}

static bool
isCompositionMetadata(const std::string &key)
{
    return key == "references" || key == "payload" || key == "inherits" ||
        key == "specializes" || key == "variantSetNames" ||
        key == "variantSelection" || key == "instanceable" || key == "clips";
}

static SdfPrimSpecHandle
ensurePrimSpec(const SdfLayerRefPtr &layer, const UsdPrim &prim)
{
    SdfPrimSpecHandle spec = layer->GetPrimAtPath(prim.GetPath());
    if (!spec)
    {
        spec = SdfCreatePrimInLayer(layer, prim.GetPath());
        spec->SetSpecifier(prim.IsDefined() ? SdfSpecifierDef : SdfSpecifierOver);
    }
    return spec;
}

static void
bakePrimFields(const SdfLayerRefPtr &layer, const UsdPrim &prim)
{
    const SdfPrimSpecHandle spec = ensurePrimSpec(layer, prim);
    spec->SetTypeName(prim.GetTypeName());

    const UsdMetadataValueMap metadata = prim.GetAllMetadata();
    for (const auto &entry : metadata)
    {
        if (!isCompositionMetadata(entry.first.GetString()) &&
            entry.first != SdfFieldKeys->TypeName)
            spec->SetInfo(entry.first, entry.second);
    }

    for (const UsdAttribute &attribute : prim.GetAttributes())
    {
        SdfAttributeSpecHandle attribute_spec = spec->GetAttributeAtPath(
            prim.GetPath().AppendProperty(attribute.GetName()));
        if (!attribute_spec)
            attribute_spec = SdfAttributeSpec::New(spec,
                attribute.GetName().GetString(), attribute.GetTypeName());

        const UsdMetadataValueMap attribute_metadata = attribute.GetAllMetadata();
        for (const auto &entry : attribute_metadata)
        {
            const std::string &key = entry.first.GetString();
            if (key != "default" && key != "timeSamples" &&
                key != "connectionPaths" && key != "typeName")
            {
                attribute_spec->SetInfo(entry.first, entry.second);
            }
        }

        std::vector<double> time_samples;
        attribute.GetTimeSamples(&time_samples);
        VtValue value;
        if (!time_samples.empty())
        {
            std::map<double, VtValue> sampled_values;
            for (double time : time_samples)
            {
                if (attribute.Get(&value, time))
                    sampled_values[time] = value;
            }
            attribute_spec->SetInfo(SdfFieldKeys->TimeSamples,
                VtValue(sampled_values));
        }
        else if (attribute.Get(&value))
        {
            attribute_spec->SetInfo(SdfFieldKeys->Default, value);
        }

        SdfPathVector connections;
        if (attribute.GetConnections(&connections))
            attribute_spec->SetInfo(SdfFieldKeys->ConnectionPaths,
                VtValue(connections));
    }

    for (const UsdRelationship &relationship : prim.GetRelationships())
    {
        const SdfPath property_path = prim.GetPath().AppendProperty(
            relationship.GetName());
        SdfRelationshipSpecHandle relationship_spec = layer->GetRelationshipAtPath(
            property_path);
        if (!relationship_spec)
            relationship_spec = SdfRelationshipSpec::New(spec,
                relationship.GetName().GetString());

        const UsdMetadataValueMap relationship_metadata =
            relationship.GetAllMetadata();
        for (const auto &entry : relationship_metadata)
        {
            if (entry.first != SdfFieldKeys->TargetPaths)
                relationship_spec->SetInfo(entry.first, entry.second);
        }

        SdfPathVector targets;
        if (relationship.GetTargets(&targets))
            relationship_spec->SetInfo(SdfFieldKeys->TargetPaths, VtValue(targets));
    }
}

static void
bakeComposedPrim(const SdfLayerRefPtr &layer, const UsdPrim &prim,
    std::set<SdfPath> &baked_paths)
{
    if (!prim || !baked_paths.insert(prim.GetPath()).second)
        return;

    bakePrimFields(layer, prim);
    for (const UsdPrim &child : prim.GetFilteredChildren(UsdTraverseInstanceProxies()))
        bakeComposedPrim(layer, child, baked_paths);
}

static bool
bakeInstanceProxyPaths(const UsdStageRefPtr &source_stage,
    const SdfPathVector &selected_paths, SdfLayerRefPtr &output_layer)
{
    bool has_proxy = false;
    for (const SdfPath &path : selected_paths)
    {
        const UsdPrim prim = source_stage->GetPrimAtPath(path);
        if (prim && prim.IsInstanceProxy())
        {
            has_proxy = true;
            break;
        }
    }
    if (!has_proxy)
        return false;

    output_layer = SdfLayer::CreateAnonymous("ObjectMergeProxyFilter");

    std::set<SdfPath> baked_paths;
    for (const SdfPath &path : selected_paths)
    {
        UsdPrim prim = source_stage->GetPrimAtPath(path);
        std::vector<UsdPrim> ancestors;
        while (prim && !prim.GetPath().IsAbsoluteRootPath())
        {
            ancestors.push_back(prim);
            prim = prim.GetParent();
        }
        for (auto it = ancestors.rbegin(); it != ancestors.rend(); ++it)
        {
            if (baked_paths.insert(it->GetPath()).second)
                bakePrimFields(output_layer, *it);
        }
        bakeComposedPrim(output_layer, source_stage->GetPrimAtPath(path),
            baked_paths);
    }
    return true;
}

static bool
filterLayerByPattern(SdfLayerRefPtr &layer, HUSD_AutoReadLock &source_lock,
    const char *pattern, int node_id, double time, UT_String &error_message)
{
    const std::string pattern_string(pattern);
    SdfPathVector selected_paths;
    const UsdStageRefPtr &source_stage = source_lock.data()->stage();
    bool explicit_paths_only = !pattern_string.empty() && pattern_string[0] == '/' &&
        pattern_string.find_first_of("*?{}[]") == std::string::npos;

    if (explicit_paths_only)
    {
        std::istringstream path_stream(pattern_string);
        std::string path_string;
        bool missing_path = false;

        while (path_stream >> path_string)
        {
            if (!SdfPath::IsValidPathString(path_string.c_str()))
            {
                explicit_paths_only = false;
                break;
            }

            const SdfPath path(path_string);
            if (!source_stage->GetPrimAtPath(path))
                missing_path = true;
            else
                selected_paths.push_back(path);
        }

        if (explicit_paths_only)
        {
            if (missing_path || selected_paths.empty())
            {
                error_message = "No primitive exists at one or more absolute paths.";
                return false;
            }

            if (selected_paths.size() == 1 && selected_paths[0].IsAbsoluteRootPath())
                return true;
        }
        else
        {
            selected_paths.clear();
        }
    }

    if (!explicit_paths_only)
    {
        HUSD_FindPrims finder(source_lock, HUSD_TRAVERSAL_DEFAULT_WITH_PROXIES);
        if (!finder.addPattern(pattern, node_id, HUSD_TimeCode(time)))
        {
            error_message = finder.getLastError();
            return false;
        }

        UT_StringArray path_strings;
        finder.getExpandedPathSet().getPathsAsStrings(path_strings);
        selected_paths.reserve(path_strings.size());
        for (exint i = 0; i < path_strings.size(); ++i)
            selected_paths.emplace_back(path_strings(i).buffer());
    }

    if (bakeInstanceProxyPaths(source_stage, selected_paths, layer))
        return true;

    SdfPrimSpecHandle root = layer->GetPseudoRoot();
    if (!root)
        return false;
    pruneUnmatchedChildren(root, selected_paths);
    return true;
}

class LOP_ObjMerge final : public LOP_Node
{
public:
    static OP_Node *myConstructor(OP_Network *net, const char *name,
        OP_Operator *op);
    static PRM_Template myTemplateList[];

protected:
    OP_ERROR cookMyLop(OP_Context &context) override;

    LOP_ObjMerge(OP_Network *net, const char *name, OP_Operator *op)
        : LOP_Node(net, name, op)
    {
    }
};

static PRM_Name theSourceName("sourcelop", "Source LOP / SOP");
static PRM_Name thePrimitivesName("primitives", "Primitives");
static PRM_Name theCopyContentsName("copycontents", "Sublayer Style");
static PRM_Name theEnablePathPrefixName("enable_pathprefix", "Import Path Prefix");
static PRM_Name thePathPrefixName("pathprefix", "Import Path Prefix");
static PRM_Default theSourceDefault(0, "");
static PRM_Default thePrimitivesDefault(0, "");
#if SYS_VERSION_MAJOR_INT >= 22
static PRM_Default theCopyContentsDefault(0, "merge");
#else
static PRM_Default theCopyContentsDefault(0, "off");
#endif
static PRM_Default theEnablePathPrefixDefault(0, "1");
static PRM_Default thePathPrefixDefault(0, "/$OS");

static PRM_Name theCopyContentsChoices[] = {
    PRM_Name("off", "Add SOP Layer As New Sublayer"),
    PRM_Name("merge", "Merge SOP Layer Into Existing Active Layer"),
    PRM_Name("on", "Copy SOP Layer Into New Active Layer"),
    PRM_Name(nullptr),
};
static PRM_ChoiceList theCopyContentsChoiceList(PRM_CHOICELIST_SINGLE,
    theCopyContentsChoices);
static PRM_SpareData theEnablePathPrefixSpareData(
    PRM_SpareArgs()
        << PRM_SpareToken(PRM_SpareData::getLookToken(), "square"));

// Builds the same primitive pattern menu the native Configure Primitives LOP
// offers: the shipped expression presets, followed by the collections and
// selection rules authored on the source LOP stage.
static const char *thePrimitivesMenuScript = R"PY(
import hou
import loputils

menu = list(loputils.createPrimPatternMenu(None, None))
try:
    source = kwargs['node'].parm('sourcelop').evalAsNode()
except Exception:
    source = None
if source is not None and source.type().category() == hou.lopNodeTypeCategory():
    extra = loputils.createCollectionsMenu(source)
    if extra:
        menu += ['_separator_', '_separator_'] + extra
    extra = loputils.createSelectionRulesMenu(source)
    if extra:
        menu += ['_separator_', '_separator_'] + extra
return menu
)PY";

// Identical to the native Configure Primitives reselect button: viewport
// picking by default, Ctrl/Command for the primitive picker dialog, Shift for
// the primitive pattern editor and Alt to toggle the display flag movement.
static const char *thePrimitivesSelectScript = R"PY(
import hou
import loputils

try:
    source = kwargs['node'].parm('sourcelop').evalAsNode()
except Exception:
    source = None
if source is not None and source.type().category() == hou.lopNodeTypeCategory():
    loputils.selectPrimsInParm(kwargs, True, allowinstanceproxies=True,
                               lopparmname='sourcelop')
else:
    hou.ui.displayMessage(
        'Primitive picking needs a LOP source. With a SOP or object source, '
        'type the destination USD path instead (for example /geo1).',
        title='Object Merge LOP')
)PY";

static PRM_ChoiceList thePrimitivesChoiceList(PRM_CHOICELIST_TOGGLE,
    thePrimitivesMenuScript, CH_PYTHON_SCRIPT);

static PRM_SpareData thePrimitivesSpareData(
    PRM_SpareArgs()
        << PRM_SpareToken(PRM_SPARE_USDPATHTYPE_TOKEN,
            PRM_SpareData::usdPathTypePrimList.second)
        << PRM_SpareToken(PRM_SPARE_SCRIPT_ACTION_TOKEN,
            thePrimitivesSelectScript)
        << PRM_SpareToken(PRM_SPARE_SCRIPT_ACTION_ICON_TOKEN,
            "BUTTONS_reselect")
        << PRM_SpareToken(PRM_SPARE_SCRIPT_ACTION_HELP_TOKEN,
            "Select primitives in the Scene Viewer or Scene Graph Tree pane.\n"
            "Ctrl-click to select using the primitive picker dialog.\n"
            "Shift-click to select using the primitive pattern editor.\n"
            "Alt-click to toggle whether the display flag follows the "
            "selection."));

PRM_Template
LOP_ObjMerge::myTemplateList[] =
{
    PRM_Template(PRM_STRING, PRM_TYPE_DYNAMIC_PATH, 1,
        &theSourceName, &theSourceDefault,
        nullptr, nullptr, nullptr, nullptr),
    PRM_Template(PRM_STRING, 1, &thePrimitivesName, &thePrimitivesDefault,
        &thePrimitivesChoiceList, nullptr, nullptr, &thePrimitivesSpareData),
    PRM_Template(PRM_ORD, 1, &theCopyContentsName, &theCopyContentsDefault,
        &theCopyContentsChoiceList, nullptr, nullptr, nullptr, 1,
        "Choose whether each imported SOP is added as a sublayer, merged "
        "into the current active layer, or copied into a new active layer."),
    PRM_Template(PRM_JOINED_TOGGLE, 1, &theEnablePathPrefixName,
        &theEnablePathPrefixDefault, nullptr, nullptr, nullptr,
        &theEnablePathPrefixSpareData),
    PRM_Template(PRM_STRING, 1, &thePathPrefixName, &thePathPrefixDefault,
        nullptr, nullptr, nullptr, nullptr, 1,
        "Absolute USD path used as the import root for SOP and OBJ sources. "
        "When disabled, Primitives supplies the destination path."),
    PRM_Template(),
};

// USD prim names must be identifiers; Houdini object names are not
// guaranteed to be. Map any other character to '_' so every object can
// become a legal USD prim (mirroring how sceneimport sanitizes names).
static std::string
sanitizePrimName(const char *name)
{
    std::string result;
    if (name)
    {
        for (const char *c = name; *c; ++c)
        {
            const char ch = *c;
            if ((ch >= 'a' && ch <= 'z') || (ch >= 'A' && ch <= 'Z') ||
                (ch >= '0' && ch <= '9') || ch == '_')
                result += ch;
            else
                result += '_';
        }
    }
    if (result.empty())
        result = "obj";
    if (result[0] >= '0' && result[0] <= '9')
        result.insert(result.begin(), '_');
    return result;
}

static bool
importObjectHierarchy(LOP_ObjMerge *self, OP_Context &context,
    HUSD_AutoWriteLock &writelock,
    OBJ_Node *obj, const SdfPath &node_path, bool is_root, double time,
    int depth, bool &imported_anything)
{
    if (!obj || node_path.IsEmpty() || depth > 512)
        return false;

    self->addExtraInput(obj, OP_INTEREST_DATA);
    if (obj->error() >= UT_ERROR_FATAL)
        return false;

    UT_DMatrix4 transform;
    bool has_transform = is_root
        ? obj->getLocalToWorldTransform(context, transform)
        : obj->getLocalTransform(context, transform);
    const UT_DMatrix4 *transform_ptr = has_transform ? &transform : nullptr;

    SOP_Node *display_sop = obj->getDisplayOutputNode(context, true);
    if (display_sop)
    {
        self->addExtraInput(display_sop, OP_INTEREST_DATA);
        if (display_sop->error() >= UT_ERROR_FATAL)
            return false;
        if (importSOPWithNativeLayer(writelock, display_sop, context,
            node_path, transform_ptr, time))
            imported_anything = true;
    }

    if (!node_path.IsAbsoluteRootPath())
    {
        UsdGeomXform object_root =
            UsdGeomXform::Define(writelock.data()->stage(), node_path);
        if (!object_root)
            return false;
        authorObjectTransform(object_root, transform_ptr, UsdTimeCode(time));
    }

    bool ok = true;
    for (int i = 0; i < obj->getNchildren(); ++i)
    {
        OP_Node *child = obj->getChild(i);
        OBJ_Node *child_obj = child ? CAST_OBJNODE(child) : nullptr;
        if (!child_obj)
            continue;
        const SdfPath child_path = node_path.AppendChild(
            TfToken(sanitizePrimName(child_obj->getName().buffer())));
        if (!importObjectHierarchy(self, context, writelock, child_obj,
            child_path, false, time, depth + 1, imported_anything))
            ok = false;
    }
    return ok;
}

OP_Node *
LOP_ObjMerge::myConstructor(OP_Network *net, const char *name,
    OP_Operator *op)
{
    return new LOP_ObjMerge(net, name, op);
}

OP_ERROR
LOP_ObjMerge::cookMyLop(OP_Context &context)
{
    UT_String source_path;
    evalString(source_path, theSourceName, 0, context.getTime());

    if (!source_path.isstring() || !source_path.length())
    {
        addError(LOP_INVALID_LOP_PATH,
            "Source must point to a LOP, SOP, or geometry object node.");
        return error();
    }

    OP_Node *source_node = findNode(source_path);
    if (!source_node)
    {
        UT_WorkBuffer message;
        message.sprintf("Source node path is invalid: %s",
            source_path.buffer());
        addError(LOP_INVALID_LOP_PATH, message.buffer());
        return error();
    }

    if (source_node == this)
    {
        addError(LOP_INVALID_LOP_PATH,
            "Source cannot reference this merge node.");
        return error();
    }

    LOP_Node *source_lop = CAST_LOPNODE(source_node);
    SOP_Node *source_sop = CAST_SOPNODE(source_node);
    OBJ_Node *source_obj = CAST_OBJNODE(source_node);
    OP_Network *source_network = source_node->isNetwork()
        ? static_cast<OP_Network *>(source_node) : nullptr;
    OP_Network *source_obj_network = !source_lop && !source_sop && !source_obj
        ? source_network : nullptr;
    if (!source_lop && !source_sop && !source_obj && !source_obj_network)
    {
        UT_WorkBuffer message;
        message.sprintf("Source is not a LOP, SOP, or geometry object: %s",
            source_path.buffer());
        addError(LOP_INVALID_LOP_PATH, message.buffer());
        return error();
    }

    SdfLayerRefPtr source_layer;
    GU_DetailHandle source_geo;
    OBJ_Node *transform_obj = nullptr;
    UT_String prim_path;
    evalString(prim_path, thePrimitivesName, 0, context.getTime());
    UT_String path_prefix;
    if (evalInt(theEnablePathPrefixName, 0, context.getTime()))
        evalString(path_prefix, thePathPrefixName, 0, context.getTime());

    if (source_lop)
    {
        addExtraInput(source_lop, OP_INTEREST_DATA);
        const HUSD_DataHandle &source_data =
            source_lop->getCookedDataHandle(context);
        if (source_lop->error() >= UT_ERROR_FATAL)
            return source_lop->error();

        HUSD_AutoReadLock source_lock(source_data);
        if (!source_lock.data() || !source_lock.data()->stage())
        {
            addError(LOP_INVALID_LOP_PATH,
                "Source LOP does not provide a valid USD stage.");
            return error();
        }

        source_layer = UsdUtilsFlattenLayerStack(
            source_lock.data()->stage(), "Object Merge LOP");
        if (!source_layer)
        {
            addError(LOP_INVALID_LOP_PATH,
                "Could not flatten the Source LOP stage.");
            return error();
        }

        if (prim_path.isstring() && prim_path.length())
        {
            UT_String pattern_error;
            if (!filterLayerByPattern(source_layer, source_lock,
                prim_path.buffer(), getUniqueId(), context.getTime(),
                pattern_error))
            {
                UT_WorkBuffer message;
                if (pattern_error.isstring() && pattern_error.length())
                    message.sprintf("Primitives filter '%s': %s",
                        prim_path.buffer(), pattern_error.buffer());
                else
                    message.sprintf("Invalid Primitives pattern: %s",
                        prim_path.buffer());
                addError(LOP_INVALID_LOP_PATH, message.buffer());
                return error();
            }
        }
    }
    else
    {
        if (path_prefix.isstring() && path_prefix.length())
            prim_path = path_prefix;
        else if (!prim_path.isstring() || !prim_path.length())
            prim_path = std::string("/") + source_node->getName().buffer();
        if (prim_path.buffer()[0] != '/' ||
            !SdfPath::IsValidPathString(prim_path.buffer()))
        {
            addError(LOP_INVALID_LOP_PATH,
                "Import Path Prefix or Primitives must be an absolute USD "
                "path for SOP/OBJ sources.");
            return error();
        }

        if (source_sop)
        {
            addExtraInput(source_node, OP_INTEREST_DATA);
            SOP_Node *cooked_sop = nullptr;
            source_geo = source_sop->getCookedViewGeoHandle(
                context, 0, &cooked_sop);
            if (cooked_sop && cooked_sop != source_sop)
                addExtraInput(cooked_sop, OP_INTEREST_DATA);
            if (source_sop->error() >= UT_ERROR_FATAL ||
                (cooked_sop && cooked_sop->error() >= UT_ERROR_FATAL))
                return source_node->error();
            if (!source_geo.isValid())
            {
                addError(LOP_INVALID_LOP_PATH,
                    "Source does not provide valid display geometry.");
                return error();
            }
            transform_obj = CAST_OBJNODE(source_sop->getCreator());
            if (transform_obj)
                addExtraInput(transform_obj, OP_INTEREST_DATA);
        }
    }

    UT_DMatrix4 object_transform;
    const UT_DMatrix4 *object_transform_ptr = nullptr;
    if (transform_obj)
    {
        if (!transform_obj->getLocalToWorldTransform(context, object_transform))
        {
            addError(LOP_INVALID_LOP_PATH,
                "Could not evaluate the source object transform.");
            return error();
        }
        object_transform_ptr = &object_transform;
    }

    if (cookModifyInput(context) >= UT_ERROR_FATAL)
        return error();

    HUSD_AutoWriteLock writelock(editableDataHandle());
    SOPImportStyle import_style(writelock,
        evalInt(theCopyContentsName, 0, context.getTime()));
    if (!source_lop && !import_style.initialize())
    {
        addError(LOP_INVALID_LOP_PATH,
            "Could not initialize the requested Sublayer Style.");
        return error();
    }
    if (source_lop)
    {
        HUSD_EditLayers edit_layers(writelock);
        edit_layers.setEditRootLayer(true);
        edit_layers.setAddLayerPosition(0);
        if (!edit_layers.addLayer(source_layer->GetIdentifier(),
            HUSD_LayerOffset()))
        {
            addError(LOP_INVALID_LOP_PATH,
                "Could not add the source to the output stage.");
            return error();
        }
    }
    else if (source_obj_network)
    {
        addExtraInput(source_obj_network, OP_INTEREST_DATA);
        bool imported_anything = false;
        bool ok = true;
        const SdfPath network_path(prim_path.buffer());
        UT_DMatrix4 network_transform;
        OBJ_Node *network_obj = CAST_OBJNODE(source_obj_network);
        const UT_DMatrix4 *network_transform_ptr = nullptr;
        if (network_obj &&
            network_obj->getLocalToWorldTransform(context, network_transform))
            network_transform_ptr = &network_transform;
        if (!network_path.IsAbsoluteRootPath())
        {
            UsdGeomXform network_root =
                UsdGeomXform::Define(writelock.data()->stage(), network_path);
            if (!network_root)
                return error();
            authorObjectTransform(network_root, network_transform_ptr,
                UsdTimeCode(context.getTime()));
        }
        for (int i = 0; i < source_obj_network->getNchildren(); ++i)
        {
            OBJ_Node *child = CAST_OBJNODE(source_obj_network->getChild(i));
            if (!child)
                continue;
            const SdfPath child_path = network_path.AppendChild(
                TfToken(sanitizePrimName(child->getName().buffer())));
            if (!importObjectHierarchy(this, context, writelock, child,
                child_path, network_path.IsAbsoluteRootPath(),
                context.getTime(), 0, imported_anything))
                ok = false;
        }
        if (!ok || !imported_anything)
        {
            addError(LOP_INVALID_LOP_PATH,
                "Could not import the source object hierarchy.");
            return error();
        }
    }
    else if (source_obj)
    {
        bool imported_anything = false;
        if (!importObjectHierarchy(this, context, writelock,
            source_obj, SdfPath(prim_path.buffer()), true,
            context.getTime(), 0, imported_anything) || !imported_anything)
        {
            addError(LOP_INVALID_LOP_PATH,
                "Could not import the source object hierarchy.");
            return error();
        }
    }
    else
    {
        if (!importSOPWithNativeLayer(writelock, source_sop,
            context, SdfPath(prim_path.buffer()), object_transform_ptr,
            context.getTime()))
        {
            addError(LOP_INVALID_LOP_PATH,
                "Could not import the source SOP geometry.");
            return error();
        }
    }

    if (!source_lop && !import_style.finishImport())
    {
        addError(LOP_INVALID_LOP_PATH,
            "Could not consolidate the imported SOP layers.");
        return error();
    }

    if (source_lop || source_sop || source_obj || source_obj_network)
        setLastModifiedPrimsWithPathExpression(writelock, "//*");
    else
        setLastModifiedPrims(prim_path.buffer());
    return error();
}

}

void
newLopOperator(OP_OperatorTable *table)
{
    OP_Operator *op = new OP_Operator(
        "objmergelop",
        "Object Merge LOP",
        LOP_ObjMerge::myConstructor,
        LOP_ObjMerge::myTemplateList,
        (unsigned)0,
        (unsigned)0);
    op->setIconName("LOP_objmergelop");
    op->setOpTabSubMenuPath("Xr Toolkit");
    table->addOperator(op);
}