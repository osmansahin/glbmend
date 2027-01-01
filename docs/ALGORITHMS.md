# Algorithms and references

All code outside `third_party/` was written for this project from the descriptions in the publications below. No code was taken from the authors' repositories.

## Rasteriser (`raster.hpp`)
Edge functions on fixed point coordinates (1/256 pixel) with a top-left fill rule, so neighbouring triangles neither overlap nor leave gaps. Clipping against the near and far planes and a guard band. Triangles are sorted into horizontal bands that are drawn in parallel; the result does not depend on the thread count. Output per pixel: triangle, perspective correct barycentrics, depth.
- J. Pineda, *A Parallel Algorithm for Polygon Rasterization*, SIGGRAPH 1988.
- J. Blinn, *Hyperbolic Interpolation*, IEEE CG&A 1992.
- I. Sutherland, G. Hodgman, *Reentrant Polygon Clipping*, CACM 1974.

## Repair (`repair.hpp`)
Decoders of the TRELLIS family leave a thin wall around an empty interior, with pinholes that lead into it and loose flakes on badly observed sides.
1. Every edge of a regular grid is intersected exactly with the input triangles. This keeps the true surface position instead of a voxelised one.
2. Open space and enclosed cavities are flooded in the order of falling distance to the surface. Both floods meet at the narrowest point of a hole. A cavity counts as enclosed when a ball of the hole radius cannot leave it. Narrow gaps such as those between fingers contain no such ball and stay open.
3. The closing patches slide towards the mouth of the hole.
4. A wall thinner than a cell can pass between two grid nodes without catching either. Such a grid edge crosses the surface twice, and the node closer to the wall is added to it. Added nodes are joined over shared faces at once, otherwise the wall would fall apart into crumbs.
5. Thin plates that hang on one side only are removed. Thin walls, which are held along their outline, stay.
6. Ambiguous grid patterns are resolved so that the surface is a manifold; one dual vertex per cell; vertices return to the input surface; new patches are faired with a thin plate energy. Input patches that are wound the wrong way round are recognised by the open space behind them and turned first.
7. Where the input has an edge, the dual vertex moves onto it: the planes of the crossings of a cell are intersected in the least squares sense, along the directions that are well determined. Short runs of such vertices are noise and are undone, and so is every move that folds a triangle.
- T. Ju, F. Losasso, S. Schaefer, J. Warren, *Dual Contouring of Hermite Data*, SIGGRAPH 2002.
- F. Nooruddin, G. Turk, *Simplification and Repair of Polygonal Models Using Volumetric Techniques*, TVCG 2003.
- T. Ju, *Robust Repair of Polygonal Models*, SIGGRAPH 2004.
- F. Meyer, *Topographic Distance and Watershed Lines*, Signal Processing 1994.
- L. Latecki, U. Eckhardt, A. Rosenfeld, *Well-Composed Sets*, CVIU 1995.
- S. Gibson, *Constrained Elastic Surface Nets*, MICCAI 1998.
- X. Sun et al., *Fast and Effective Feature-Preserving Mesh Denoising*, TVCG 2007; Y. Zheng et al., *Bilateral Normal Filtering for Mesh Denoising*, TVCG 2011 (optional denoise step).

## Flat and round faces (`shapes.hpp`)
Only with `--hard-surface`. Planes, cylinders, cones and balls are guessed from a few samples, the guess that most connected samples agree with is fitted by least squares, and the search goes on with what is left; a second pass looks for small faces only where nothing was found. Any curved surface is flat in a small enough patch, so a face is refused when the distances inside it change steadily from the middle outwards or from one end to the other. Every vertex then takes the face it follows best, neighbours preferring to agree, and the faces are fitted again to what they own. Directions that are almost the same become the same, and parallel cylinders on almost one axis share it. Vertices move to their face, on a border to where both faces meet. Where two faces meet without an edge, and next to surface without a face, the step is spread over a band. A vertex never moves more than four tenths of the way to an opposite wall.
- R. Schnabel, R. Wahl, R. Klein, *Efficient RANSAC for Point-Cloud Shape Detection*, Computer Graphics Forum 2007.
- I. Kasa, *A Circle Fitting Procedure and Its Error Analysis*, IEEE Trans. Instrumentation and Measurement 1976.
- J. Besag, *On the Statistical Analysis of Dirty Pictures*, JRSS B 1986 (neighbours agree: iterated conditional modes).

## Background removal (`mask.hpp`)
The colour of the background is modelled over the picture from its border, so a gradient does no harm. What is connected to the border and close to that colour is background; darker places of the same hue next to the object are its shadow. The border of the object gets partial alpha.

## Parts of an assembly (`parts.hpp`)
The glTF tree is kept as text that this program does not need to understand, and only the meshes are replaced. Pieces of one part with the same material are joined and welded, then simplified step by step; after every step the distance between both surfaces is measured, and the last step under the limit is kept. A part is hidden when hardly any ray (one in a thousand) from its surface gets outside.

## Camera fit (`camera.hpp`)
When no azimuth is given, 24 directions are scored roughly and the best few get a short fit, level and from above. When no elevation is given either and the level result is not clearly good, the same search runs once more around an elevation of 50 degrees, and the pose with the clearly lower cost wins. Seven parameters: azimuth, elevation, roll, distance, scale, image offset. The cost combines silhouette mismatch weighted by distance with the distance between colour edges of the picture and depth steps or creases of the model. Several starts at low resolution, refinement at 512 pixels. A smooth displacement field then absorbs what no camera can explain, because the generated shape never matches its picture exactly.
- J. Nelder, R. Mead, *A Simplex Method for Function Minimization*, Computer Journal 1965.
- G. Borgefors, *Distance Transformations in Digital Images*, CVGIP 1986.
- P. Besl, N. McKay, *A Method for Registration of 3-D Shapes*, TPAMI 1992 (the elastic step is a 2D relative of ICP).

## Colour (`color.hpp`)
Pictures are divided into connected material regions. Regions spread over the surface by shortest paths; concave creases are expensive, so borders settle where cloth meets skin. Materials that rarely reach the outline of the picture (face, hands) spread less, and a hidden point prefers what reaches the outline at its height. The seen surface also votes: which material was seen at this height, with this slope, this far from the middle? A pot is iron at the foot and bronze at the belly from every side, and what looks down on a melon is rind. The votes of one direction have to predict what the other directions show, separately for every material, before they may speak. They overrule the paths only in patches deeper than 4 % of the longest side, and only against a material that hardly shows at that height; when the raw colours are good enough to guide the hidden side they are not asked at all. Areas with a gradual border are one material when they differ only in brightness, or when the brighter one is the darker one plus white: shaded fur and the sheen on leather. If the raw model has colours that tell the materials apart where a picture shows them, they also guide the hidden side. Shading is estimated as spherical harmonics of the normal plus occlusion and divided out. Unseen areas get the diffused region colour plus fine detail from a well lit patch of the same material; a patch whose contrast sits in a few wide spots (a crease in skin, a lock of hair) is not repeated. The diffusion is solved on cells of 1/80 of the longest side, so the tone of the seen border fades out over the same distance on a coarse and on a fine mesh; the colour it fades to is a median in which surface that faces the viewer counts less than surface next to the outline. Wider clouds (bone, patina, rind) are made from random fields at two sizes, with the strength and the direction in colour that were measured on the seen side. Only changes of hue count there, with the lightness that goes along with them: a change of lightness alone is a fold or a shadow.
- E. Dijkstra, *A Note on Two Problems in Connexion with Graphs*, 1959.
- R. Ramamoorthi, P. Hanrahan, *An Efficient Representation for Irradiance Environment Maps*, SIGGRAPH 2001.
- E. Heitz, F. Neyret, *High-Performance By-Example Noise using a Histogram-Preserving Blending Operator*, HPG 2018 (idea of the triangular grid only).

With `--mirror` the upright plane that maps the surface best onto itself is searched. If the halves are close enough, every picture is flipped and fitted from the mirrored direction with a twentieth of its weight, so it only decides where nothing else looks. A flipped picture that fits clearly worse than its original is dropped.

## Baking and scene
The simplifier can let two parts of a surface touch in one point; each part then gets its own copy of that point. Texels take their colour from the high surface along the normal or from its closest point, and only from faces that look the same way, so that the two sides of a thin wall do not mix.
- M. Garland, P. Heckbert, *Surface Simplification Using Quadric Error Metrics*, SIGGRAPH 1997 (through meshoptimizer).
- T. Möller, B. Trumbore, *Fast, Minimum Storage Ray/Triangle Intersection*, JGT 1997.
- C. Ericson, *Real-Time Collision Detection*, 2005, section 5.1.5 (closest point on a triangle).
- T. Duff et al., *Building an Orthonormal Basis, Revisited*, JCGT 2017.
- B. Walter et al., *Microfacet Models for Refraction through Rough Surfaces*, EGSR 2007.
