# U.S. UAS regulatory overview

**Research date:** 2026-12-29  
**Scope:** Public FAA materials relevant to a U.S. small UAS package-delivery concept. This is a software planning aid, not legal advice, a compliance determination, or an authorization to operate.

| Topic | Current public-source snapshot | AEROX consequence | Open work |
| --- | --- | --- | --- |
| Part 107 | FAA's current overview describes the small-UAS framework, including pilot certification, registration, operational limits, and visual-line-of-sight requirements with waiver pathways. The overview was updated 2026-07-06. | Keep the simulator's operating envelope and pilot/authorization assumptions configurable. Do not treat a software gate as an FAA waiver or approval. | Determine the actual aircraft, weight, operation, airspace, and applicable waivers with aviation counsel and the FAA. |
| Part 89 Remote ID | FAA says registered or registrable unmanned aircraft must comply with Part 89 operating requirements, subject to stated exceptions. | The current no-RF Remote ID component is simulation-only and does not satisfy a broadcast or network Remote ID requirement. | Select compliant aircraft/module and verify configuration and operating conditions. |
| Part 135 package delivery | FAA describes package delivery as an operator-certification and airspace-authorization process with environmental and operational requirements; the FAA page says operators need a Part 135 certificate and BVLOS relief where applicable. | AEROX mission, maintenance, dispatch, and evidence software does not grant operator authority or establish aircraft airworthiness. | Map the specific proposed service and aircraft to the current certification path, exemptions, operating specifications, airspace permissions, and NEPA/local obligations. |
| Part 108 BVLOS rulemaking | OIRA lists the FAA final rule “Normalizing Unmanned Aircraft Systems Beyond Visual Line of Sight Operations” (RIN 2120-AL82) as having completed review on 2026-12-22, “consistent with change”; the record has no publication date. | Do not encode a proposed or unpublished rule as an effective operational requirement. | Recheck the Federal Register and FAA materials before design freeze or any operation; update this matrix after publication/effective-date review. |
| State/local, privacy, and site requirements | FAA's package-delivery material points operators to state/local requirements, community engagement, and site/environmental considerations. Requirements vary by location. | The repository has no jurisdiction-aware legal rules engine. | Identify each hub, route, property owner, municipality, state, and affected community; obtain local review. |

## Primary sources

- FAA, [Small Unmanned Aircraft Systems (UAS) Regulations (Part 107)](https://www.faa.gov/newsroom/small-unmanned-aircraft-systems-uas-regulations-part-107), updated 2026-07-06.
- FAA, [Remote Identification (RID) Compliance](https://www.faa.gov/licenses_certificates/aircraft_certification/aircraft_registry/RID).
- FAA, [Package Delivery by Drone (Part 135)](https://www.faa.gov/uas/advanced_operations/package_delivery_drone).
- OIRA, [RIN 2120-AL82 review record](https://www.reginfo.gov/public/do/eoDetails?rrid=1460211), review concluded 2026-12-22; no publication date shown in the record checked on the research date.
- Federal Register, [Normalizing Unmanned Aircraft Systems Beyond Visual Line-of-Sight Operations (2025 NPRM)](https://www.federalregister.gov/documents/2025/08/07/2025-14992/normalizing-unmanned-aircraft-systems-beyond-visual-line-of-sight-operations).

## Maintenance

Recheck the primary sources at each release and before any real-world operation. Record the exact effective rule text, exemptions, certificates, operating specifications, and jurisdiction-specific advice that apply. This matrix does not replace that review.
