# Regras permanentes do projeto

- Manter a arquitetura modular e independente de hardware.
- Desacoplar a lógica da missão dos adaptadores.
- Usar Z positivo para cima no referencial comum; declarar unidades e conversões.
- Representar dados ausentes explicitamente; nunca substituí-los silenciosamente por zero.
- Desenvolver e verificar incrementalmente com `unittest`.
- Segurança por padrão: sem comandos reais à aeronave, salvo etapa explicitamente autorizada e validada.
- Atualizar documentação quando comportamento, interface ou configuração mudar.
- Restringir cada etapa ao escopo indicado; não adiantar etapas futuras.
- Não realizar commits ou pushes automaticamente.
